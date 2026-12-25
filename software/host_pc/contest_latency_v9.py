"""Optional same-clock latency witness. No depth, camera or control writes.
A 16-byte marker follows a completed coordinate. The FPGA timestamps a verified
marker, bounding time to a coordinate from above including the return path.
"""
import binascii,ctypes,math,queue,re,struct,threading,time,zlib
from collections import Counter
from udp_contest_v9 import CLOCK
from contest_record_v9 import sample_id,stat
from status_osc9_v9 import REPORT

U32=0xffffffff
U64=(1<<64)-1
REPLY=struct.Struct("<2sIIIQH")


def crc(buf):
    return binascii.crc_hqx(buf,0xffff)


def marker(frame,token,tick):
    msg=struct.pack("<2sIII",b"\xa5\x3a",frame,token,tick&U32)
    return msg+struct.pack("<H",crc(msg))


def request(f,position):
    if not f["calib_id"] or not position or not position.get("found"):return None
    key=sample_id(f)
    if position.get("frame_key")!=key:raise ValueError("latency_frame_mismatch")
    if not all(math.isfinite(float(a)) for a in position["xyz_mm"]):raise ValueError("latency_xyz")
    # Timestamp is from the left sensor. Compute a separate bound from
    # the earlier of the two VSYNC detections. No PC epoch correction.
    c=f["certificate"]
    return dict(frame_key=key,xyz=list(position["xyz_mm"]),tick=c["tick"],frame=f["frame_id"],
                crc=f["crc32"],dt=c["dt_cyc"],committed=c["commit_ticks"],received=f["seconds"],
                host_ms=position["last_packet_to_result_ms"])


class Ledger:
    def __init__(self):
        self.buf=bytearray()
        self.counts=Counter()
        self.pending={}
        self.prev=None
        self.last_report=None
        self.sequence=0

    def expire(self,now):
        for key in list(self.pending):
            if now-self.pending[key]["received"]>.30:
                del self.pending[key]
                self.counts["expired"]+=1

    def issue(self,item,now):
        self.expire(now)
        if not 0<=now-item["received"]<.15:
            self.counts["late_request"]+=1
            return None
        # Two adjacent hardware reports are required before writing. Reports
        # are a passive port sanity check. They are never used for timing.
        if (not self.last_report or not 0<=now-self.last_report[1]<.14 or
                ((self.last_report[0]-item["frame"]+1)&U32)>5):
            self.counts["no_board_report"]+=1
            return None
        self.sequence=(self.sequence+1)&U32
        token=zlib.crc32(struct.pack("<III3d",self.sequence,item["frame"],item["crc"],*item["xyz"]))
        key=(item["frame"],token,item["tick"]&U32)
        self.pending[key]=item
        self.counts["issued"]+=1
        return marker(*key)

    def receive(self,data,now):
        self.expire(now)
        self.buf.extend(data)
        while self.buf:
            k=self.buf.find(b"\xa5")
            if k<0:
                self.buf.clear()
                return
            if k:del self.buf[:k]
            if len(self.buf)<2:return
            code=self.buf[1]
            if code not in (57,59):
                del self.buf[:1]
                continue
            n=REPORT.size if code==57 else REPLY.size
            if len(self.buf)<n:return
            row=bytes(self.buf[:n])
            if code==57:
                _,led,errors,fid,dt,lines,stale,drops=REPORT.unpack(row)
                sane=(led&0x88)==0x88 and errors==0 and abs(lines)<=1 and abs(dt)<=65535
                if sane and self.prev is not None and ((fid-self.prev[0])&U32)==1 and 0<=now-self.prev[1]<.16:
                    self.last_report=(fid,now)
                else:self.last_report=None
                self.prev=(fid,now) if sane else None
                self.counts["telemetry"]+=1
                del self.buf[:n]
                continue
            _,fid,token,lo,end,c=REPLY.unpack(row)
            if c!=crc(row[:-2]):
                self.counts["crc"]+=1
                del self.buf[:1]
                continue
            del self.buf[:n]
            item=self.pending.pop((fid,token,lo),None)
            if item is None:
                self.counts["unmatched"]+=1
                continue
            ticks=(end-item["tick"])&U64
            if not item["committed"]<=ticks<=CLOCK//5:
                self.counts["impossible"]+=1
                continue
            first=max(0,item["dt"])
            self.counts["matched"]+=1
            yield dict(kind="location_bound",frame_key=item["frame_key"],frame=fid,token=token,
                       request_hex=marker(fid,token,lo).hex(),reply_hex=row.hex(),
                       start_left=item["tick"],end_fpga=end,start_dt_ticks=item["dt"],
                       earlier_vsync_to_commit_ms=1000*(first+item["committed"])/CLOCK,
                       left_vsync_to_ack_ms=1000*ticks/CLOCK,upper_ms=1000*(ticks+first)/CLOCK,
                       last_packet_to_xyz_ms=item["host_ms"],includes_uart=True,end_to_end_ms=None)


class Port:
    """Local serial port selected explicitly by the operator. No remote adapters."""
    def __init__(self,name):
        if not re.fullmatch(r"COM[1-9]\d{0,2}",name,re.I):raise ValueError("use a local COM number")
        from serial_win32 import Win32Serial
        from ctypes import wintypes as w
        self.send=ctypes.WinDLL("kernel32",use_last_error=True).WriteFile
        self.send.argtypes=[w.HANDLE,ctypes.c_void_p,w.DWORD,ctypes.POINTER(w.DWORD),ctypes.c_void_p]
        self.send.restype=w.BOOL
        self.dev=Win32Serial(name.upper(),921600,timeout_ms=2)
        self.dword=w.DWORD

    def read(self):return self.dev.read(128)

    def write(self,b):
        n=self.dword()
        if not self.send(self.dev.handle,b,len(b),ctypes.byref(n),None) or n.value!=len(b):
            raise OSError("short timing marker")

    def close(self):self.dev.close()


class Witness:
    def __init__(self,name,device=None):
        self.port=device if device is not None else Port(name)
        self.name=name
        self.inbox=queue.Queue(1)
        self.out=queue.SimpleQueue()
        self.ledger=Ledger()
        self.stop=threading.Event()
        self.failure=""
        self.skipped=0
        self.evaluated=0
        self.bounds=[]
        self.last=None
        self.t=threading.Thread(target=self.worker,name="OSC9-TimeWitness",daemon=True)
        self.t.start()

    def submit(self,f,result):
        item=request(f,result)
        if item is None:return
        self.evaluated+=1
        try:self.inbox.put_nowait(item)
        except queue.Full:self.skipped+=1

    def worker(self):
        until=None
        try:
            while True:
                for x in self.ledger.receive(self.port.read(),time.perf_counter()):self.out.put(x)
                try:entry=self.inbox.get_nowait()
                except queue.Empty:entry=None
                if entry:
                    data=self.ledger.issue(entry,time.perf_counter())
                    if data:self.port.write(data)
                if self.stop.is_set():
                    if until is None:until=time.perf_counter()+.12
                    if not self.ledger.pending or time.perf_counter()>until:break
        except Exception as exc:self.failure=str(exc) or type(exc).__name__
        finally:self.port.close()

    def drain(self,session):
        while True:
            try:r=self.out.get_nowait()
            except queue.Empty:break
            self.last=(r["frame"],r["upper_ms"],time.perf_counter())
            self.bounds.append(r["upper_ms"])
            session.action(r)

    def note(self):
        if self.failure:return "计时串口不可用"
        if not self.last or time.perf_counter()-self.last[2]>.5:return "等待同帧计时回执"
        i,ms,_=self.last
        return f"#{i}  坐标延迟上界 {ms:.2f} ms  含回传"

    def close(self,session):
        self.stop.set()
        self.t.join(.6)
        self.drain(session)
        return dict(port=self.name,attempted=self.evaluated,skipped=self.skipped,matched=len(self.bounds),
                    unresolved=len(self.ledger.pending),counts=dict(self.ledger.counts),
                    error="thread_open" if self.t.is_alive() else self.failure,
                    upper_ms=stat(self.bounds) if self.bounds else None,
                    includes_uart=True,exact_end_to_end_ms=None)
