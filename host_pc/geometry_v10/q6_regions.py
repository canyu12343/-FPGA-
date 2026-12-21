"""Display-only corroboration at a regular subset of unmodified FPGA Q6 samples.

The original Q6/confidence fields remain immutable. No inferred depth or fill.
"""
from pathlib import Path
import ctypes as C
import os,subprocess,tempfile,hashlib,functools
import numpy as np
HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
CPP=HERE/"q6_regions.cpp"
COMPILER=Path("D:/computer/mingw64/bin/g++.exe")
TARGET=ROOT/".sim_out/v10/verification"
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
DLL=TARGET/("cells_"+digest(CPP)[:16]+".dll")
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
    lib.cell_bits.argtypes=[C.c_void_p]*4+[C.c_int,C.c_int,C.c_void_p,C.c_size_t,C.c_int]
    lib.cell_bits.restype=C.c_int
    return lib

def observe(left,right,q,c,scalar=False):
    if q.ndim!=2:raise ValueError("raster dimensions")
    h,w=q.shape
    pairs=(left,right,q,c)
    if not (16<=w<=1280 and 16<=h<=720) or any(
          v.shape!=q.shape or v.dtype!=t for v,t in zip(pairs,(np.uint8,np.uint8,np.uint16,np.uint8))):
        raise ValueError("raster shape or dtype")
    planes=[np.require(v,requirements=("C","A")) for v in pairs]
    out=np.empty((h,w),np.uint8)
    if loaded().cell_bits(*(p.ctypes.data for p in planes),w,h,out.ctypes.data,out.size,int(scalar)):
        raise ValueError("support verification")
    return out

def select(z):
    # At least two strong witnesses or three witnesses of either grade.
    return ((z>=192)&(((z&56)>=16)|((z&7)>=3)))

# Bits 0..2 count admissible anchors, 3..5 strong ones, 6..7 axial consistency.
def masks(z):
    count=z&7
    solid=(z>>3)&7
    local=z>>6
    return dict(pair=((solid>=2)|(count>=3))&(local==3),
                stable=(count>=2)&((solid>=1)|(count>=3))&(local==3),
                one=(count>=1)&(local>=2),
                two=(count>=2)&(local>=2),
                crisp=(count>=2)&(local>=3),
                relaxed=((solid>=1)|(count>=2))&(local>=2),
                strong=((solid>=1)|(count>=3))&(local>=3),
                photo=(solid>=2)&(local>=2))
if __name__=="__main__":build()
