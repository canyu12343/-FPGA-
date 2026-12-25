"""OSC9 receive acceleration with explicit outage recovery on the existing socket.

The first, last, irregular and disputed blocks take the original decoder path.
Only validated contiguous interior slots can be copied together. Every frame
still goes through the original CRC, confidence, certificate and time checks.
"""
import ctypes as C
import os
from pathlib import Path
import subprocess
import tempfile
import time
import socket
import sys

if __name__=="__main__":
    sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from contest_native_v9 import (ROOT,COMPILER,BufferedReceiver,digest,STRIDE,BATCH,HEADER,SOURCE)
from udp_contest_v9 import HEAD, ZERO

HERE=Path(__file__).resolve().parent
SRC=HERE/"osc9_span_v10.cpp"
TARGET=ROOT/".sim_out/v10/rx"
DLL=TARGET/("span_"+digest(SRC)[:16]+".dll")
SIG=DLL.with_suffix(".sha256")
if (STRIDE,BATCH,HEADER.size,HEAD.size,len(ZERO))!=(1456,256,16,32,64):
    raise RuntimeError("receiver ABI changed")

def signature():
    if (not DLL.is_file() or not SIG.is_file() or DLL.resolve()!=DLL or SIG.resolve()!=SIG or
            digest(DLL)!=SIG.read_text(encoding="ascii").strip()):
        raise ValueError("Build the local reader with python -B software/host_pc/geometry_v10/input_v10.py --build")
    return dict(driver=digest(Path(__file__)),span=digest(SRC),dll=digest(DLL))

def library():
    signature()
    lib=C.CDLL(str(DLL))
    lib.osc9_span.argtypes=[C.c_void_p,C.c_uint,C.c_char_p,C.c_uint,C.c_double,C.c_double]
    lib.osc9_span.restype=C.c_uint
    return lib

def build():
    if os.name!="nt" or C.sizeof(C.c_void_p)!=8:raise RuntimeError("Win64 only")
    TARGET.mkdir(parents=True,exist_ok=True)
    if not DLL.exists():
        with tempfile.TemporaryDirectory(dir=TARGET) as temp:
            f=Path(temp)/DLL.name
            subprocess.run([COMPILER,"-std=c++17","-O3","-static","-shared","-Wall","-Wextra","-Werror",
                            "-Wl,--no-insert-timestamp",SRC,"-o",f],check=True,timeout=120)
            tag=digest(f)
            f.rename(DLL)
            with SIG.open("x",encoding="ascii") as out:out.write(tag+"\n")
    library()
    print(signature())

class LocalReceiver(BufferedReceiver):
    def __init__(self,profile):
        super().__init__(profile)
        if (profile.width,profile.height,profile.count,profile.epoch,profile.calib_id,profile.flags)!=(640,480,1600,1,0,12):
            raise ValueError("only the verified VGA identity profile is supported")
        self.fast=library()
        self.batch=C.create_string_buffer(STRIDE*BATCH)
        self.raw=memoryview(self.batch).cast("B")
        self.address=C.addressof(self.batch)
        self.fast_count=0
        self.epochs=0
        self.discarded=0
        self._expected=None
        self._recent=None

    def details(self):
        return dict(interior=self.fast_count,recoveries=self.epochs,
                    discarded_kernel=self.discarded,capacity=8192,seen=self.seen)

    def accept(self,n):
        if not 0<n<=BATCH:raise ValueError("bad batch size")
        dec=self.dec
        raw=self.raw
        end=n*STRIDE
        i=0
        while i<end:
            if dec.current is not None and dec.remaining>1 and dec.terminal is None and dec.timeout<=.65:
                start=1600-dec.remaining
                if self._recent!=(dec.current,dec.skew):
                    self._recent=(dec.current,dec.skew)
                    self._expected=HEAD.pack(b"OSC9",dec.current,0,1600,640,480,0,1,dec.skew,0,12,6,7,2)+ZERO
                cap=min((end-i)//STRIDE,dec.remaining-1)
                size=self.fast.osc9_span(self.address+i,cap,self._expected,start,dec.t0,dec.timeout)
                if size and not any(dec.pieces[start:start+size]):
                    stop=i+size*STRIDE
                    dec.pieces[start:start+size]=[bytes(raw[j+112:j+STRIDE]) for j in range(i,stop,STRIDE)]
                    dec.remaining-=size
                    self.fast_count+=size
                    i=stop
                    continue
            stamp,length,peer=HEADER.unpack_from(raw,i)
            if length>1440:raise ValueError("oversized native batch entry")
            self.ingest(bytes(raw[i+16:i+16+length]),SOURCE if peer else None,stamp)
            i+=STRIDE

    def outage(self,reason):
        self.epochs+=1
        self.dec._reject(reason)
        self._recent=None
        self._expected=None
        with self.lock:
            self.gen+=1
            self.ring.clear()
            self.times.clear()
            self.hw.clear()

    def drain_socket(self,sock,stop):
        # Never wait for future packets or retain a possibly stale prefix.
        tmp=bytearray(65536)
        start=time.perf_counter()
        sock.setblocking(False)
        n=0
        try:
            while not stop.is_set():
                try:sock.recvfrom_into(tmp)
                except BlockingIOError:break
                n+=1
                if time.perf_counter()-start>.50 or n>65536:
                    raise RuntimeError("cannot drain stalled socket")
        finally:
            sock.setblocking(True)
            self.discarded+=n
            if n:self.dec.counts["kernel_discard"]+=n

    def _run(self,sock,stop,peer):
        lib=self.lib
        ip=int.from_bytes(socket.inet_aton(peer[0]),"big")
        try:
            sock.setblocking(True)
            while not stop.is_set():
                handle=lib.osc9_open(sock.fileno(),ip,peer[1])
                if not handle:raise OSError("cannot start native OSC9 input")
                reason=None
                try:
                    while not stop.is_set():
                        n=lib.osc9_take(handle,self.batch,BATCH)
                        if n==-10055:
                            reason="spool_overrun"
                            break
                        if n<0:raise OSError("Winsock receive failed "+str(-n))
                        now=time.perf_counter()
                        if not n:
                            self.ingest(None,None,now)
                            continue
                        self.seen+=n
                        lag=now-HEADER.unpack_from(self.raw)[0]
                        if lag<-.002:raise ValueError("future receiver clock")
                        self.max_delay=max(self.max_delay,lag)
                        if lag>.30:
                            reason="stale_batch"
                            break
                        self.accept(n)
                finally:
                    peak=lib.osc9_close(handle)
                    self.high_water=max(self.high_water,peak)
                if reason=="spool_overrun" and peak!=8192:
                    raise OSError("Winsock 10055 without ring saturation")
                if reason:
                    self.outage(reason)
                    self.drain_socket(sock,stop)
        except Exception as exc:
            self.failure=str(exc) or type(exc).__name__
        finally:
            with self.lock:
                self.gen+=1
                self.ring.clear()
                self.closed=True

if __name__=="__main__":
    if sys.argv[1:]!=["--build"]:raise SystemExit("use --build")
    build()
