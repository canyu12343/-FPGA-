"""Precompute the immutable Q4 map only. Verify all current pixels of both eyes."""
import ctypes as C
import hashlib,os,subprocess,tempfile
from pathlib import Path
import numpy as np
HERE=Path(__file__).resolve()
SOURCE=HERE.with_name("calibrated_grid.cpp")
ROOT=HERE.parents[3]
LOCAL=ROOT/".sim_out"/"v11"/"grids"
COMPILER=Path("D:/computer/mingw64/bin/g++.exe")
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
MODULE=LOCAL/("grid_"+sha(SOURCE)[:20]+".dll")
STAMP=MODULE.with_suffix(".sha256")
LIB=None


def attach():
    global LIB
    if LIB is not None:return True
    if os.name!="nt" or C.sizeof(C.c_void_p)!=8 or not MODULE.exists():return False
    if (not STAMP.is_file() or MODULE.resolve()!=MODULE or STAMP.resolve()!=STAMP
            or STAMP.read_text("ascii").strip()!=sha(MODULE)):
        raise ValueError("grid verifier kernel digest mismatch")
    lib=C.CDLL(str(MODULE))
    for proc in (lib.build_plan,lib.validate_rectified):
        proc.argtypes=[C.c_void_p,C.c_size_t]*2
        proc.restype=C.c_int
    LIB=lib
    return True


def build():
    if os.name!="nt" or C.sizeof(C.c_void_p)!=8:raise RuntimeError("Windows x64 required")
    LOCAL.mkdir(exist_ok=True,parents=True)
    if not MODULE.exists():
        with tempfile.TemporaryDirectory(dir=LOCAL) as td:
            out=Path(td)/MODULE.name
            subprocess.run([COMPILER,"-O3","-std=c++17","-Wall","-Wextra","-Werror","-ffp-contract=off",
                     "-static","-shared","-Wl,--no-insert-timestamp",SOURCE,"-o",out],check=True,timeout=150)
            tag=sha(out)
            out.rename(MODULE)
            with STAMP.open("x",encoding="ascii") as h:h.write(tag+"\n")
    if not attach():raise RuntimeError("not supported")
    print("grid verifier kernel ready",MODULE.name,sha(MODULE))



class Plan:
    def __init__(self,grid):
        if not attach():raise RuntimeError("grid checker not built")
        if type(grid) is not bytes or len(grid)!=31*41*8:raise ValueError("invalid grid")
        values=np.frombuffer(grid,dtype="<i2")
        table=np.empty(2*640*480,dtype="<u4")
        if LIB.build_plan(values.ctypes.data,values.size,table.ctypes.data,table.size)!=0:
            raise ValueError("failed to initialize grid table")
        self.digest=hashlib.sha256(grid).hexdigest()
        self.plan=np.frombuffer(table.tobytes(),dtype="<u4")

    def check(self,frame):
        if type(frame) is not bytes or len(frame)!=640*480*7:raise ValueError("full frame required")
        return LIB.validate_rectified(frame,len(frame),self.plan.ctypes.data,self.plan.size)


if __name__=="__main__":build()
