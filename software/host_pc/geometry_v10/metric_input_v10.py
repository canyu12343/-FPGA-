"""Locked VGA OSC9 profile with complete, independent bilinear verification.
The caller is responsible for verifying the calibration and bitstream receipt.
"""
from .input_v10 import (LocalReceiver,BufferedReceiver,signature,library,COMPILER,TARGET,HERE,
                        digest,C,os,tempfile,subprocess,Path,STRIDE,BATCH,HEADER,HEAD,ZERO,SOURCE)
from udp_contest_v9 import Profile,Decoder
import numpy as np
import hashlib,zlib

CPP=HERE/"metric_grid_v10.cpp"
DLL=TARGET/("grid_phys_"+digest(CPP)[:16]+".dll")
SIG=DLL.with_suffix(".sha256")

def version():
    if not (DLL.is_file() and SIG.is_file() and DLL.resolve()==DLL and SIG.resolve()==SIG and
            SIG.read_text(encoding="ascii").strip()==digest(DLL)):
        raise ValueError("build metric grid verifier first")
    return dict(input=signature(),driver=digest(Path(__file__)),cpp=digest(CPP),dll=digest(DLL))

def metric_lib():
    version()
    lib=C.CDLL(str(DLL))
    lib.verify_metric_pair.argtypes=[C.c_char_p,C.c_size_t,C.c_void_p,C.c_size_t]
    lib.verify_metric_pair.restype=C.c_int
    return lib

def build():
    if os.name!="nt" or C.sizeof(C.c_void_p)!=8:raise RuntimeError("Win64 only")
    TARGET.mkdir(parents=True,exist_ok=True)
    if not DLL.exists():
        with tempfile.TemporaryDirectory(dir=TARGET) as td:
            dest=Path(td)/DLL.name
            subprocess.run([COMPILER,"-std=c++17","-O3","-static","-shared","-Wall","-Wextra","-Werror",
                            "-Wl,--no-insert-timestamp",CPP,"-o",dest],check=True,timeout=120)
            tag=digest(dest)
            dest.rename(DLL)
            with SIG.open("x",encoding="ascii") as f:f.write(tag+"\n")
    metric_lib()
    return version()

class MetricDecoder(Decoder):
    def __init__(self,cfg,blob,key):
        if not isinstance(blob,bytes) or len(blob)!=41*31*8 or hashlib.sha256(blob).hexdigest()!=key:
            raise ValueError("wrong grid digest")
        if (not isinstance(cfg,Profile) or cfg.calib_id in (0,0x09000001,0xFADE0001) or
            cfg.epoch in (1,89) or (cfg.width,cfg.height)!=(640,480)):
            raise ValueError("physical profile required")
        grid=np.frombuffer(blob,dtype="<i2").reshape(31,41,4)
        y,x=np.mgrid[:31,:41]
        if np.array_equal(grid[...,0],256*x) and np.array_equal(grid[...,2],256*x):
            raise ValueError("identity or row diagnostic is not a physical map")
        super().__init__(cfg)
        self.grid=np.frombuffer(blob,dtype="<i2")
        self.lib=metric_lib()
        self.validated=0

    def rows(self,data):
        if not isinstance(data,bytes):raise TypeError("packet image")
        return self.lib.verify_metric_pair(data,len(data),self.grid.ctypes.data,self.grid.size)

    def push(self,packet,addr,now=None):
        f=super().push(packet,addr,now)
        if f is not None:
            errors=self.rows(f["raw"])
            if errors:
                self.counts["row_fault"]+=1
                raise ValueError("luma disagrees with bound physical grid: "+str(errors))
            self.validated+=1
        return f

class MetricInput(LocalReceiver):
    def __init__(self,profile,blob,key):
        BufferedReceiver.__init__(self,profile)
        self.dec=MetricDecoder(profile,blob,key)
        self.fast=library()
        self.batch=C.create_string_buffer(STRIDE*BATCH)
        self.raw=memoryview(self.batch).cast("B")
        self.address=C.addressof(self.batch)
        self.fast_count=self.epochs=self.discarded=0
        self._expected=self._recent=None
        self.epoch=profile.epoch
        self.spec=profile

    def accept(self,n):
        # Construct the expected header from the locked profile, including
        # epoch, not from the packet under examination. Irregular packets
        # always use the strict per-packet decoder.
        if not 0<n<=BATCH:raise ValueError("bad batch")
        dec=self.dec
        raw=self.raw
        end=n*STRIDE
        i=0
        while i<end:
            if dec.current is not None and dec.remaining>1 and dec.terminal is None and dec.timeout<=.65:
                start=1600-dec.remaining
                if self._recent!=(dec.current,dec.skew):
                    self._recent=(dec.current,dec.skew)
                    self._expected=HEAD.pack(b"OSC9",dec.current,0,1600,640,480,self.spec.calib_id,self.epoch,dec.skew,0,self.spec.flags,6,7,2)+ZERO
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
            if length>1440:raise ValueError("oversized native packet")
            self.ingest(bytes(raw[i+16:i+16+length]),SOURCE if peer else None,stamp)
            i+=STRIDE
