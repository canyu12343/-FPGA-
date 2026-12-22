"""Windows loopback only. Force a real reader ring overrun using generated frames.

The diagnostic pauses the consumer, not the native ring. The station's real
NIC, camera port and live receiver are not used in this test.
"""
from dev_pixels import WORK,require,sha,store,Path,np,time,get,stamp
from range_predict import identity,restore,folder,wire
from geometry_v11 import isolated_input as iso,grid_cache
from geometry_v11.queued_reader import Queued,CAP
import argparse,threading,socket,hashlib


def packetize(frame):
    p=frame["raw"]
    c=wire.CERT.pack(*(frame["certificate"][k] for k in wire.KEYS))
    for k in range(1600):
        end=k==1599
        hdr=wire.HEAD.pack(b"OSC9",frame["frame_id"],k,1600,640,480,frame["calib_id"],
                 frame["cfg_epoch"],0,frame["crc32"] if end else 0,(frame["flags"]&~1)|int(end),6,7,2)
        yield hdr+(c if end else wire.ZERO)+p[1344*k:1344*(k+1)]


class Results:
    def __init__(self):
        self.breaks=[]
        self.rows=[]
    def invalidate(self,gen):
        self.breaks.append(gen)
    def next(self,gen,f,counts):
        self.rows.append((gen,f["frame_id"],f["crc32"]))


def run(mode):
    root=folder("Range1")
    case=root/"group_00"
    proof=get(case/"summary.json")
    _,_,geom,grid,_,sig=identity(proof["inputs"]["key"])
    require(sig==proof["inputs"] and sig["generated_in_memory"] and not sig["physically_captured"]
            and mode in ("wide","iocp"),"generated inputs only")
    frames=[restore(case,r,geom) for r in proof["frames"][:3]]
    require(len(frames)==3,"three input frames")
    groups=[list(packetize(f)) for f in frames]
    sender=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    sender.bind(("127.0.0.1",0))
    addr=None
    rebound=threading.Event()
    stop=threading.Event()
    blocked=threading.Event()
    def bind():
        nonlocal addr
        sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,16<<20)
        sock.setsockopt(socket.SOL_SOCKET,socket.SO_EXCLUSIVEADDRUSE,1)
        sock.bind(addr or ("127.0.0.1",0))
        if addr is None:addr=sock.getsockname()
        else:rebound.set()
        return sock
    class Hold(Queued):
        def run(self,sock,gate):
            self._run(sock,gate,sender.getsockname())
        def accept(self,n):
            if self.dec.validated==1 and not blocked.is_set():
                blocked.set()
                time.sleep(2.0)
            return super().accept(n)

    rx=Hold(geom.wire,grid,hashlib.sha256(grid).hexdigest(),mode)
    rx.delivery=Results()
    rx.dec.rows=grid_cache.Plan(grid).check
    errors=[]
    def transmit():
        try:
            def put(data):
                for i,p in enumerate(data):
                    sender.sendto(p,addr)
                    if i%35==34:time.sleep(.0005)
            put(groups[0])
            t=time.monotonic()+2.
            while rx.dec.validated==0 and time.monotonic()<t:time.sleep(.005)
            require(rx.dec.validated==1,"initial frame")
            put(groups[1][:120])
            require(blocked.wait(2.),"did not pause")
            for _ in range(12):put(groups[1])
            require(rebound.wait(3.),"rebind")
            put(groups[2])
            t=time.monotonic()+1.5
            while rx.dec.validated<2 and time.monotonic()<t:time.sleep(.005)
        except BaseException as exc:errors.append(str(exc))
        finally:stop.set()
    worker=threading.Thread(target=transmit,daemon=True)
    try:
        n=iso.pump(rx,stop,bind,worker.start)
        worker.join(5.)
    finally:sender.close()
    print("loop",rx.high_water,n,rx.epochs,rx.dec.counts,rx.delivery.rows,rx.failure,errors)
    require(not errors and not rx.failure and not worker.is_alive(),"receiver test")
    require(n==rx.epochs==rx.dec.counts["spool_overrun"]==1 and rx.high_water==CAP,"controlled outage")
    truth=[(frames[i]["frame_id"],frames[i]["crc32"]) for i in (0,2)]
    require([row[1:] for row in rx.delivery.rows]==truth and
            rx.delivery.rows[-1][0]>rx.delivery.rows[0][0],"incorrect continuity")
    print(mode,rx.totals)
    print("PASS native overrun and same-loopback-port reset, interrupted epoch, two exact full frames")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("mode")
    run(p.parse_args().mode)
