"""Win64 alternatives to the 8192-record receiver, with the identical frame validator.

Each queue is bound to a newly opened socket. A release never retains the
socket across an outage. Deferred imports keep the existing station usable
without these optional locally compiled DLLs.
"""
from pathlib import Path
import ctypes as ct
import hashlib,os,socket,subprocess,tempfile,time
import contest_native_v9 as base
from .isolated_input import Publish

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[2]
TARGET=ROOT/".sim_out/v11/socket"
SOURCE=HERE/"udp_queue.cpp"
PROFILE=("direct","wide","iocp")
DEPTH=256
CAP=16384
STATS=("posts","notifications","partial","calls","ready_peak","unexpected","packets","closed_pending")
Vector=ct.c_uint64*len(STATS)
if (base.STRIDE,base.BATCH,base.HEADER.size)!=(1456,256,16):raise RuntimeError("UDP ABI")


def recipe(mode):
    if mode=="wide":
        data=base.CPP.read_bytes()
        marker=b"constexpr unsigned N=8192;"
        if data.count(marker)!=1:raise ValueError("unknown direct receiver")
        return data.replace(marker,b"constexpr unsigned N=16384;")
    if mode!="iocp":raise ValueError(mode)
    return SOURCE.read_bytes()


def names(mode):
    body=recipe(mode)
    key=hashlib.sha256(body).hexdigest()
    p=TARGET/(mode+"_"+key[:20]+".dll")
    return body,key,p,p.with_suffix(".sha256")


def version(mode):
    if mode=="direct":
        f,sig=base.names()
        if f.resolve()!=f or base.digest(f)!=sig.read_text().strip():raise ValueError("direct reader")
        return dict(mode=mode,capacity=8192,src=base.digest(base.CPP),dll=base.digest(f))
    _,key,p,sig=names(mode)
    if p.resolve()!=p or sig.resolve()!=sig or base.digest(p)!=sig.read_text().strip():
        raise ValueError("compile selected receiver first")
    return dict(mode=mode,capacity=CAP,src=key,dll=base.digest(p),driver=base.digest(Path(__file__)),
                queued=DEPTH if mode=="iocp" else 0)


def library(mode):
    version(mode)
    if mode=="direct":return base.library()
    lib=ct.CDLL(str(names(mode)[2]))
    start=[ct.c_uint64,ct.c_uint32,ct.c_uint16]
    take=[ct.c_void_p,ct.c_void_p,ct.c_uint32]
    if mode=="wide":
        lib.osc9_open.argtypes=start
        lib.osc9_open.restype=ct.c_void_p
        lib.osc9_take.argtypes=take
        lib.osc9_take.restype=ct.c_int
        lib.osc9_close.argtypes=[ct.c_void_p]
        lib.osc9_close.restype=ct.c_uint32
    else:
        lib.queue_open.argtypes=start+[ct.c_uint32,ct.c_uint32]
        lib.queue_open.restype=ct.c_void_p
        lib.queue_take.argtypes=take
        lib.queue_take.restype=ct.c_int
        lib.queue_close.argtypes=[ct.c_void_p,ct.POINTER(ct.c_uint64)]
        lib.queue_close.restype=ct.c_int
    return lib


def build(mode):
    if os.name!="nt" or ct.sizeof(ct.c_void_p)!=8:raise RuntimeError("Win64")
    body,key,dll,sig=names(mode)
    TARGET.mkdir(parents=True,exist_ok=True)
    if not dll.exists():
        with tempfile.TemporaryDirectory(dir=TARGET) as temp:
            src=Path(temp)/"receiver.cpp"
            binary=Path(temp)/dll.name
            src.write_bytes(body)
            subprocess.run([base.COMPILER,"-std=c++17","-O2","-static","-shared","-Wall","-Wextra",
                    "-Werror","-Wl,--no-insert-timestamp",src,"-lws2_32","-o",binary],check=True,timeout=120)
            if key!=hashlib.sha256(recipe(mode)).hexdigest():raise RuntimeError("source drift")
            h=base.digest(binary)
            binary.rename(dll)
            with sig.open("x",encoding="ascii") as f:f.write(h+"\n")
    library(mode)
    return version(mode)


class Session:
    def __init__(self,lib,mode,sock,peer):
        self.lib=lib
        self.mode=mode
        self.stats={}
        ip=int.from_bytes(socket.inet_aton(peer[0]),"big")
        args=(sock.fileno(),ip,peer[1])
        if mode=="iocp":
            p=lib.queue_open(*args,CAP,DEPTH)
            self.get=lib.queue_take
        else:
            p=lib.osc9_open(*args)
            self.get=lib.osc9_take
        if not p:raise OSError("open failed")
        self.p=p

    def read(self,buf):
        if not self.p:raise RuntimeError("closed")
        return self.get(self.p,buf,base.BATCH)

    def close(self):
        if not self.p:raise RuntimeError("closed")
        p,self.p=self.p,None
        if self.mode!="iocp":return self.lib.osc9_close(p)
        values=Vector()
        peak=self.lib.queue_close(p,values)
        self.stats=dict(zip(STATS,values,strict=True))
        if peak<0 or self.stats["unexpected"]:raise OSError("native queue "+str(-peak))
        return peak


class Queued(Publish):
    def __init__(self,spec,grid,key,mode):
        super().__init__(spec,grid,key)
        if mode not in ("wide","iocp"):raise ValueError("dedicated receiver")
        self.lib=library(mode)
        self.mode=mode
        self.totals={}

    def details(self):
        return dict(super().details(),capacity=CAP,native=self.totals)

    def _run(self,sock,stop,peer):
        try:
            sock.setblocking(True)
            if stop.is_set():return
            stream=Session(self.lib,self.mode,sock,peer)
            reason=None
            try:
                while not stop.is_set():
                    n=stream.read(self.batch)
                    if n==-10055:
                        reason="spool_overrun"
                        break
                    if n<0:raise OSError("UDP error "+str(-n))
                    now=time.perf_counter()
                    if not n:
                        self.ingest(None,None,now)
                        continue
                    self.seen+=n
                    lag=now-base.HEADER.unpack_from(self.raw)[0]
                    if lag<-.002:raise ValueError("receiver clock")
                    self.max_delay=max(self.max_delay,lag)
                    if lag>.30:
                        reason="stale_batch"
                        break
                    self.accept(n)
            finally:
                peak=stream.close()
                for k,n in stream.stats.items():
                    y=self.totals.get(k,0)
                    self.totals[k]=max(n,y) if k=="ready_peak" else y+n
                self.high_water=max(self.high_water,peak)
            if reason=="spool_overrun" and peak!=CAP:raise OSError("10055 without ring saturation")
            if reason:
                self.outage(reason)
                self.drain_socket(sock,stop)
        except Exception as e:self.failure=str(e) or type(e).__name__
        finally:
            with self.lock:
                self.gen+=1
                self.ring.clear()
                self.closed=True
