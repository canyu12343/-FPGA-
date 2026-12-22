"""Native implementation of robust line likelihood and Schur elimination."""
import ctypes as C
import hashlib,os,subprocess,tempfile
from pathlib import Path
import numpy as np
HERE=Path(__file__).resolve()
SOURCE=HERE.with_name("strip_normal.cpp")
SOURCES=(SOURCE,)
ROOT=HERE.parents[2]
LOCAL=ROOT/".sim_out"/"v11"/"profiles"
COMPILER=Path("D:/computer/mingw64/bin/g++.exe")
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
MODULE=LOCAL/("radiance_"+hashlib.sha256("".join(map(sha,SOURCES)).encode("ascii")).hexdigest()[:20]+".dll")
STAMP=MODULE.with_suffix(".sha256")
LIB=None


def attach():
    global LIB
    if LIB is not None:return True
    if os.name!="nt" or C.sizeof(C.c_void_p)!=8 or not MODULE.exists():return False
    if (not STAMP.is_file() or MODULE.resolve()!=MODULE or STAMP.resolve()!=STAMP
            or STAMP.read_text("ascii").strip()!=sha(MODULE)):
        raise ValueError("radiance kernel digest mismatch")
    lib=C.CDLL(str(MODULE))
    lib.pg_strip_normal.argtypes=[C.c_void_p,C.c_size_t]*10
    lib.pg_strip_normal.restype=C.c_int
    LIB=lib
    return True


def build():
    if os.name!="nt" or C.sizeof(C.c_void_p)!=8:raise RuntimeError("Windows x64 required")
    LOCAL.mkdir(exist_ok=True,parents=True)
    if not MODULE.exists():
        with tempfile.TemporaryDirectory(dir=LOCAL) as td:
            out=Path(td)/MODULE.name
            subprocess.run([COMPILER,"-O3","-std=c++17","-Wall","-Wextra","-Werror","-ffp-contract=off",
                     "-static","-shared","-Wl,--no-insert-timestamp",*SOURCES,"-o",out],check=True,timeout=150)
            tag=sha(out)
            out.rename(MODULE)
            with STAMP.open("x",encoding="ascii") as h:h.write(tag+"\n")
    if not attach():raise RuntimeError("not supported")
    print("radiance kernel ready",MODULE.name,sha(MODULE))



def pair(args):
    return [v for x in args for v in (x.ctypes.data,x.size)]


def fixed(o):
    """Immutable measured pixels, patch correlations and brightness priors."""
    n=len(o["values"])
    k=len(o["faces"])+3
    p=len(o["pts"])
    ids=np.asarray(o["ids"]);group=np.asarray(o["group"])
    prior=np.asarray(o["prior"])
    if (not 4<=k<=6 or not 1<=n<=768 or not 1<=p<=32768 or ids.shape!=(n,9) or
            group.shape!=(n,) or group.dtype.kind not in "iu" or ids.dtype.kind not in "iu" or
            group.min()<0 or group.max()>=n or ids.min()<0 or ids.max()>=p or
            o["K"].shape!=(k-2,n,9,9) or o["relative"].shape!=(p,2) or
            o["values"].shape!=(n,9) or o["mean"].shape!=(k,) or
            prior.shape!=(k,k) or not np.array_equal(np.diag(np.diag(prior)),prior)):
        raise ValueError("invalid_strips")
    texture=np.ascontiguousarray(o["K"].transpose(1,0,2,3),"d")
    if not np.allclose(texture,texture.swapaxes(-1,-2),rtol=1.e-9,atol=1.e-8):
        raise ValueError("invalid_covariance")
    return (np.ascontiguousarray(o["relative"],"d"),np.ascontiguousarray(ids,"i4"),
        np.ascontiguousarray(group,"i4"),texture,np.ascontiguousarray(o["values"],"d"),
        np.ascontiguousarray(o["mean"],"d"),np.ascontiguousarray(np.diag(prior),"d"))


def normal(o,fractions,partial,inputs):
    if LIB is None:raise RuntimeError("prepare line kernel first")
    f=len(o["faces"]);count=len(o["pts"])
    X=np.ascontiguousarray(fractions,"d")
    D=np.ascontiguousarray(partial,"d")
    if (X.shape!=(count,f) or D.shape!=(count,f,7) or
        X.max()>1.0001 or X.min()<-.0001 or X.sum(1).max()>1.0001 or
        len(inputs)!=7 or any(not a.flags.c_contiguous or
        a.dtype!=np.dtype("i4" if i in (1,2) else "d") for i,a in enumerate(inputs))):
        raise ValueError("invalid_strip_design")
    result=np.empty(111+f,"d")
    rc=LIB.pg_strip_normal(*pair((X,D,*inputs,result)))
    if rc:
        raise ValueError({1:"invalid_strips",2:"covariance",3:"brightness_unstable",
                          4:"nonfinite_strip"}.get(rc,"line_error"))
    cost,noise,change=result[:3]
    return dict(value=float(cost),grad=result[-105:-98],info=result[-98:-49].reshape(7,7),
        cluster=result[-49:].reshape(7,7),levels=result[3:4+f].tolist(),noise=float(noise),
        change=float(change),lines=len(o["values"]),seams=int(o["seam"].sum()),contrast=o["contrast"])


if __name__=="__main__":build()
