"""OSR1 diagnostic stream. Strict OSC9 validation semantics, no protocol guessing.
Full VGA raw eyes and all measured disparity/confidence bytes are transported.
Two redundant luma channels are decoded with the fixed row grid, checked
against every fourth hardware right luma and the hardware 56-bit tuple CRC.
This profile is nonmetric and cannot accept projective/horizontal mappings.
"""
from . import row_input as old
from .input_v10 import (C,os,tempfile,subprocess,TARGET,COMPILER,Path,digest,
                        BATCH,STRIDE,HEADER as RX_META,HEAD,SOURCE)
from udp_contest_v9 import DTYPE,HEADER,PACKET,ZERO,CLOCK,certificate,Profile
from collections import deque
import time,numpy as np,zlib

SIZE=640*480
BLOCKS=SIZE//256
MAGIC=b"OSR1"
META=(6,21,3)
CPP=Path(__file__).with_suffix(".cpp")
DLL=TARGET/("unpack_"+digest(CPP)[:16]+".dll")
SIG=DLL.with_suffix(".sha256")
assert (BLOCKS,PACKET,HEADER,DTYPE.itemsize,STRIDE)==(1200,1440,96,7,1456)

def version():
    if not (DLL.is_file() and SIG.is_file() and DLL.resolve()==DLL and SIG.resolve()==SIG
            and SIG.read_text(encoding="ascii").strip()==digest(DLL)):
        raise ValueError("Unverified OSR1 decoder")
    return dict(rows=old.version(),cpp=digest(CPP),dll=digest(DLL),host=digest(Path(__file__)))

def library():
    version()
    lib=C.CDLL(str(DLL))
    lib.osr1_unpack.argtypes=[C.c_char_p,C.c_size_t,C.c_void_p,C.c_size_t,C.c_void_p,C.c_size_t]
    lib.osr1_unpack.restype=C.c_int
    return lib

def build():
    if os.name!="nt" or C.sizeof(C.c_void_p)!=8:raise RuntimeError("Win64")
    TARGET.mkdir(parents=True,exist_ok=True)
    if not DLL.exists():
        with tempfile.TemporaryDirectory(dir=TARGET) as td:
            target=Path(td)/DLL.name
            subprocess.run([COMPILER,"-std=c++17","-O3","-static","-shared","-Werror","-Wall","-Wextra",
                      "-Wl,--no-insert-timestamp",CPP,"-o",target],check=True,timeout=120)
            tag=digest(target)
            target.rename(DLL)
            with SIG.open("x",encoding="ascii") as f:f.write(tag+"\n")
    library()
    return version()

class PackedDecoder(old.RowDecoder):
    def __init__(self,cfg,grid,key):
        super().__init__(cfg,grid,key)
        if cfg!=Profile(epoch=89):raise ValueError("OSR1 is reserved for the E89 diagnostic grid")
        self.total=BLOCKS
        self.common=(MAGIC,BLOCKS,640,480,0,89)
        self.tail=((12,*META),(13,*META))
        self.expand=library()
        self.work=np.empty(SIZE*7,dtype="u1")
        self.witnesses=0
    def push(self,packet,addr,now=None):
        if now is None:now=time.perf_counter()
        self.expire(now)
        if addr!=SOURCE:
            self.counts["foreign"]+=1
            return
        if len(packet)!=PACKET:return self._reject("size")
        sig,seq,i,num,w,h,cal,epoch,skew,crc,flags,frac,stride,ver=HEAD.unpack_from(packet)
        end=i==BLOCKS-1
        if (i>=BLOCKS or (sig,num,w,h,cal,epoch)!=self.common or
            (flags,frac,stride,ver)!=self.tail[end] or abs(skew)>1 or
            (not end and (crc or packet[32:HEADER]!=ZERO))):
            return self._reject("metadata")
        if self.current!=seq:
            if self.last is not None:
                delta=(seq-self.last)&0xffffffff
                if not 0<delta<0x80000000:
                    self.counts["old"]+=1
                    return
                if delta!=1:
                    self.counts["missing"]+=delta-1
                    self.generation+=1
            if self.current is not None:self._reject("incomplete")
            self.current=self.last=seq
            self.t0=self.last_time=now
            self.skew=skew
            self.pieces=[None]*num
            self.remaining=num
            self.crc=self.terminal=None
        if self.skew!=skew:return self._reject("inconsistent")
        piece=packet[HEADER:]
        if self.pieces[i] is not None:
            if self.pieces[i]!=piece or (end and (crc!=self.crc or packet[32:HEADER]!=self.terminal)):
                return self._reject("conflict")
            self.counts["duplicate"]+=1
            return
        self.pieces[i]=piece if type(piece) is bytes else bytes(piece)
        self.remaining-=1
        if end:
            self.crc=crc
            self.terminal=bytes(packet[32:HEADER])
        if self.remaining:return
        packed=b"".join(self.pieces)
        self.pieces.clear()
        misses=self.expand.osr1_unpack(packed,len(packed),self.grid.ctypes.data,self.grid.size,
                                      self.work.ctypes.data,self.work.size)
        if misses<0:raise ValueError("incompatible grid or buffer")
        if misses:return self._reject("witness")
        if zlib.crc32(self.work)!=self.crc:return self._reject("crc")
        blob=self.work.tobytes()
        if self.rows(blob):raise ValueError("independent row decoder mismatch")
        pixels=np.frombuffer(blob,dtype=DTYPE).reshape(h,w)
        try:cert=certificate(self.terminal,pixels,cal,skew)
        except ValueError as err:return self._reject(str(err))
        if self.last_stamp is not None:
            dt=(cert["tick"]-self.last_stamp)&0xffffffffffffffff
            if not 0<dt<1<<63:return self._reject("time_order")
            if dt>int(.090*CLOCK):
                self.generation+=1
                self.counts["capture_gap"]+=1
        self.validated+=1
        self.witnesses+=SIZE//4
        self.last_stamp=cert["tick"]
        self.current=None
        self.last_complete=seq
        self.counts["complete"]+=1
        return dict(frame_id=seq,cfg_epoch=epoch,calib_id=cal,dline=skew,flags=flags,frac=frac,
                    width=w,height=h,generation=self.generation,crc32=self.crc,raw=blob,
                    seconds=now,certificate=cert,wire="OSR1",decoded_luma=True,
                    **{k:pixels[k] for k in DTYPE.names})

class Pending(PackedDecoder):
    def __init__(self,*args):
        super().__init__(*args)
        self.fifo=deque(maxlen=3)
    def push(self,*args,**kwargs):
        r=super().push(*args,**kwargs)
        if r is not None:self.fifo.append(r)
        return r

class PackedInput(old.RowInput):
    def __init__(self,cfg,grid,key,pending=False):
        super().__init__(cfg,grid,key)
        self.dec=(Pending if pending else PackedDecoder)(cfg,grid,key)
    def accept(self,n):
        if not 0<n<=BATCH:raise ValueError("bad batch")
        dec=self.dec
        raw=self.raw
        end=n*STRIDE
        i=0
        while i<end:
            if dec.current is not None and dec.remaining>1 and dec.terminal is None and dec.timeout<=.65:
                start=BLOCKS-dec.remaining
                if self._recent!=(dec.current,dec.skew):
                    self._recent=(dec.current,dec.skew)
                    self._expected=HEAD.pack(MAGIC,dec.current,0,BLOCKS,640,480,0,89,dec.skew,0,12,*META)+ZERO
                cap=min((end-i)//STRIDE,dec.remaining-1)
                size=self.fast.osc9_span(self.address+i,cap,self._expected,start,dec.t0,dec.timeout)
                if 0<size<=cap and start+size<=BLOCKS-1 and not any(dec.pieces[start:start+size]):
                    stop=i+size*STRIDE
                    dec.pieces[start:start+size]=[bytes(raw[k+112:k+STRIDE]) for k in range(i,stop,STRIDE)]
                    dec.remaining-=size
                    self.fast_count+=size
                    i=stop
                    continue
            stamp,length,peer=RX_META.unpack_from(raw,i)
            if length>1440:raise ValueError("oversized native packet")
            self.ingest(bytes(raw[i+16:i+16+length]),SOURCE if peer else None,stamp)
            i+=STRIDE
