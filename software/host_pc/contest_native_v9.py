"""Optional bounded Win64 reader. The decoder and the session gates are identical to the Python path."""
import ctypes as C
import hashlib
import os
import socket
import struct
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from contest_record_v9 import Receiver,SOURCE,ROOT

CPP=Path(__file__).resolve().with_name("osc9_rx_win.cpp")
COMPILER=Path("D:/computer/mingw64/bin/g++.exe")
LIBRARY=ROOT/".sim_out/v9/receiver"
HEADER=struct.Struct("<dII")
STRIDE=1456
BATCH=256


def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def names():
    key=digest(CPP)[:16]
    p=LIBRARY/("osc9_"+key+".dll")
    return p,p.with_suffix(".sha256")


def build():
    if os.name!="nt" or C.sizeof(C.c_void_p)!=8:raise RuntimeError("Win64 only")
    LIBRARY.mkdir(exist_ok=True,parents=True)
    dll,sig=names()
    if not dll.exists():
        with tempfile.TemporaryDirectory(dir=LIBRARY) as tmp:
            target=Path(tmp)/dll.name
            subprocess.run([str(COMPILER),"-std=c++17","-O2","-static","-shared","-Wall","-Wextra","-Werror",
                "-Wl,--no-insert-timestamp",str(CPP),"-lws2_32","-o",str(target)],check=True)
            tag=digest(target)
            target.rename(dll)
            with sig.open("x",encoding="ascii") as f:f.write(tag+"\n")
    library()
    print(dll,digest(dll))


def library():
    dll,sig=names()
    if not (dll.exists() and sig.exists() and dll.resolve()==dll and digest(dll)==sig.read_text().strip()):
        raise ValueError("Rebuild Win64 receiver with python -B software/host_pc/contest_native_v9.py --build")
    lib=C.CDLL(str(dll))
    lib.osc9_open.argtypes=[C.c_uint64,C.c_uint32,C.c_uint16]
    lib.osc9_open.restype=C.c_void_p
    lib.osc9_take.argtypes=[C.c_void_p,C.c_void_p,C.c_uint32]
    lib.osc9_take.restype=C.c_int
    lib.osc9_close.argtypes=[C.c_void_p]
    lib.osc9_close.restype=C.c_uint32
    return lib


class BufferedReceiver(Receiver):
    """Single producer in Winsock, single consumer in the exact OSC9 Python validator."""
    def __init__(self,profile):
        super().__init__(profile)
        self.lib=library()
        self.high_water=0
        self.seen=0
        self.max_delay=0.

    def run(self,sock,stop):
        self._run(sock,stop,SOURCE)

    def _run(self,sock,stop,peer):
        handle=None
        try:
            sock.setblocking(True)
            buf=C.create_string_buffer(STRIDE*BATCH)
            raw=memoryview(buf).cast("B")
            handle=self.lib.osc9_open(sock.fileno(),int.from_bytes(socket.inet_aton(peer[0]),"big"),peer[1])
            if not handle:raise OSError("cannot start native OSC9 input")
            while not stop.is_set():
                count=self.lib.osc9_take(handle,buf,BATCH)
                if count<0:raise OSError("Winsock receive failed "+str(-count))
                if not count:
                    self.ingest(None,None,time.perf_counter())
                    continue
                self.seen+=count
                for i in range(0,count*STRIDE,STRIDE):
                    stamp,n,known=HEADER.unpack_from(raw,i)
                    if i==0:
                        lag=time.perf_counter()-stamp
                        if lag<-.002 or lag>.3:raise ValueError("stale_receiver_clock")
                        self.max_delay=max(lag,self.max_delay)
                    self.ingest(bytes(raw[i+16:i+16+n]),SOURCE if known else None,stamp)
        except Exception as exc:self.failure=str(exc) or type(exc).__name__
        finally:
            if handle:self.high_water=self.lib.osc9_close(handle)
            with self.lock:
                self.gen+=1
                self.ring.clear()
                self.closed=True


if __name__=="__main__":
    if sys.argv[1:]!=["--build"]:raise SystemExit("usage: contest_native_v9.py --build")
    build()
