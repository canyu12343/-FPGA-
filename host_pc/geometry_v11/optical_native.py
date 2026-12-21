"""Local optical edge positions. A native profile computation has no access to scene labels."""
import ctypes as C
import hashlib,os,subprocess,tempfile
from pathlib import Path
import numpy as np
HERE=Path(__file__).resolve()
SOURCE=HERE.with_name("optical_profile.cpp")
ROOT=HERE.parents[2]
LOCAL=ROOT/".sim_out"/"v11"/"profiles"
COMPILER=Path("D:/computer/mingw64/bin/g++.exe")
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
MODULE=LOCAL/("edge_"+sha(SOURCE)[:20]+".dll")
STAMP=MODULE.with_suffix(".sha256")
LIB=None


def attach():
    global LIB
    if LIB is not None:return True
    if os.name!="nt" or C.sizeof(C.c_void_p)!=8 or not MODULE.exists():return False
    if (not STAMP.is_file() or MODULE.resolve()!=MODULE or STAMP.resolve()!=STAMP
            or STAMP.read_text("ascii").strip()!=sha(MODULE)):
        raise ValueError("photometric kernel digest mismatch")
    lib=C.CDLL(str(MODULE))
    lib.profile_v11.argtypes=[C.c_void_p,C.c_size_t]*3
    lib.profile_v11.restype=C.c_int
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
    print("photometric kernel ready",MODULE.name,sha(MODULE))



def estimate(lines,psf,noise,texture):
    if LIB is None:raise RuntimeError("build and verify the line kernel first")
    a=np.ascontiguousarray(lines,dtype=np.float64)
    if a.ndim!=3 or a.shape[1:]!=(13,4) or not 1<=len(a)<=4096:
        raise ValueError("invalid_line_samples")
    cfg=np.array([psf,noise,texture],dtype=np.float64)
    b=np.empty((len(a),5),dtype=np.float64)
    status=LIB.profile_v11(*(k for x in (a,cfg,b) for k in (x.ctypes.data,x.size)))
    if status or not np.isfinite(b).all():raise ValueError("invalid_optics")
    return b


if __name__=="__main__":build()
