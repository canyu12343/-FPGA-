"""Optional signed local acceleration of analytic geometry. Exact Q6 unchanged."""
import ctypes as C
import hashlib
import os
from pathlib import Path
import subprocess
import tempfile
import numpy as np

def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
ROOT=Path(__file__).resolve().parents[3]
SOURCE=Path(__file__).with_suffix(".cpp")
TARGET=ROOT/".sim_out/v10/box"
MODULE=TARGET/("planes_"+digest(SOURCE)[:20]+".dll")
SIGN=MODULE.with_suffix(".sha256")
COMPILER=Path("D:/computer/mingw64/bin/g++.exe")
LIB=None
def attach():
    global LIB
    if os.name!="nt" or C.sizeof(C.c_void_p)!=8:return False
    if not MODULE.is_file() and not SIGN.is_file():return False
    if MODULE.resolve()!=MODULE or SIGN.resolve()!=SIGN or SIGN.read_text("ascii").strip()!=digest(MODULE):
        raise ValueError("geometry kernel signature mismatch")
    lib=C.CDLL(str(MODULE))
    lib.angle_v10.argtypes=[C.c_void_p,C.c_uint,C.c_void_p,C.c_uint,C.c_double,C.c_double]
    lib.plane_v10.argtypes=[C.c_void_p,C.c_uint,C.c_void_p]
    lib.angle_v10.restype=lib.plane_v10.restype=C.c_int
    LIB=lib
    return True

def build():
    if os.name!="nt" or C.sizeof(C.c_void_p)!=8:raise RuntimeError("64-bit Windows only")
    TARGET.mkdir(exist_ok=True,parents=True)
    if not MODULE.exists():
        with tempfile.TemporaryDirectory(dir=TARGET) as td:
            out=Path(td)/MODULE.name
            subprocess.run([COMPILER,"-O3","-std=c++17","-Wall","-Wextra","-Werror","-ffp-contract=off",
                         "-static","-shared","-Wl,--no-insert-timestamp",SOURCE,"-o",out],
                         check=True,timeout=120)
            tag=digest(out)
            out.rename(MODULE)
            with SIGN.open('x',encoding="ascii") as f:f.write(tag+"\n")
    if not attach():raise RuntimeError("load")
    print("verified",MODULE.name,digest(MODULE))

def fit(x,y,d):
    n=len(x)
    src=np.ascontiguousarray((x,y,d),dtype=np.float64)
    out=np.empty(3,dtype=np.float64)
    if src.shape!=(3,n):raise ValueError("coordinates")
    if LIB.plane_v10(src.ctypes.data,n,out.ctypes.data)!=0:return None
    return out

def axes(pts,rotations,low,high):
    src=np.ascontiguousarray(pts,dtype=np.float64)
    r=np.ascontiguousarray(rotations,dtype=np.float64)
    if src.shape!=(len(src),2) or r.shape!=(len(r),2,2):raise ValueError("dimensions")
    best=LIB.angle_v10(src.ctypes.data,len(src),r.ctypes.data,len(r),low,high)
    if best<0:return None
    return rotations[best]
if __name__=="__main__":build()
