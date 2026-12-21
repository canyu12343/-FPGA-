"""Check photometric support at the single disparity reported by the FPGA.

The original Q6/confidence fields remain immutable. No inferred depth or fill.
"""
from pathlib import Path
import ctypes as C
import os,subprocess,tempfile,hashlib,functools
import numpy as np
HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
CPP=HERE/"q6_witness.cpp"
COMPILER=Path("D:/computer/mingw64/bin/g++.exe")
TARGET=ROOT/".sim_out/v10/verification"
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
DLL=TARGET/("support_"+digest(CPP)[:16]+".dll")
SIG=DLL.with_suffix(".sha256")

def version():
    if not DLL.is_file() or DLL.resolve()!=DLL or not SIG.is_file() or digest(DLL)!=SIG.read_text().strip():
        raise ValueError("local verifier missing or changed")
    return dict(dll=digest(DLL),cpp=digest(CPP),module=digest(Path(__file__)))

def build():
    if os.name!="nt" or C.sizeof(C.c_void_p)!=8:raise ValueError("Win64")
    TARGET.mkdir(exist_ok=True,parents=True)
    if not DLL.exists():
        with tempfile.TemporaryDirectory(dir=TARGET) as tmp:
            dest=Path(tmp)/DLL.name
            subprocess.run([COMPILER,"-std=c++17","-static","-shared","-O3","-Wall","-Wextra","-Werror",
                            "-Wl,--no-insert-timestamp",CPP,"-o",dest],check=True,timeout=120)
            sig=digest(dest)
            dest.rename(DLL)
            with SIG.open("x",encoding="ascii") as f:f.write(sig+"\n")
    print(version())

@functools.lru_cache(maxsize=1)
def loaded():
    version()
    lib=C.CDLL(str(DLL))
    lib.q6_bits.argtypes=[C.c_void_p]*4+[C.c_int,C.c_int,C.c_void_p,C.c_size_t]
    lib.q6_bits.restype=C.c_int
    return lib

def observe(left,right,q,c):
    if q.ndim!=2:raise ValueError("raster dimensions")
    h,w=q.shape
    pairs=(left,right,q,c)
    if not (8<=w<=1280 and 8<=h<=720) or any(
          v.shape!=q.shape or v.dtype!=t for v,t in zip(pairs,(np.uint8,np.uint8,np.uint16,np.uint8))):
        raise ValueError("raster shape or dtype")
    planes=[np.require(v,requirements=("C","A")) for v in pairs]
    out=np.empty((h,w),np.uint8)
    if loaded().q6_bits(*(p.ctypes.data for p in planes),w,h,out.ctypes.data,out.size):
        raise ValueError("support verification")
    return out

# Bits from low to high: in-bounds trusted, coherent, dense, centre refined,
# two refined neighbours, positive NCC, strong NCC, non-flat.
def masks(b):
    solid=(b&6)==6
    medium=(b&34)==34
    strong=(b&66)==66
    seed=(b&16)!=0
    bright=(b&128)!=0
    return dict(dense=solid&medium,local=medium&seed,
                strict=strong&seed,confident=strong&(solid|seed),
                verify=(strong&(solid|seed))|(medium&solid&seed),
                detail=(strong&(solid|seed))|(medium&solid&seed&bright))

if __name__=="__main__":build()
