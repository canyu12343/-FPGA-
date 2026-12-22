"""Fast evaluation of the two calibrated projections of an observed plane."""
import ctypes as C
import hashlib,os,subprocess,tempfile
from pathlib import Path
import numpy as np
HERE=Path(__file__).resolve()
SOURCE=HERE.with_name("surface_sample.cpp")
SOURCES=(SOURCE,HERE.with_name("panel_area.cpp"))
ROOT=HERE.parents[2]
LOCAL=ROOT/".sim_out"/"v11"/"profiles"
COMPILER=Path("D:/computer/mingw64/bin/g++.exe")
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
MODULE=LOCAL/("surface_"+hashlib.sha256("".join(map(sha,SOURCES)).encode("ascii")).hexdigest()[:20]+".dll")
STAMP=MODULE.with_suffix(".sha256")
LIB=None


def attach():
    global LIB
    if LIB is not None:return True
    if os.name!="nt" or C.sizeof(C.c_void_p)!=8 or not MODULE.exists():return False
    if (not STAMP.is_file() or MODULE.resolve()!=MODULE or STAMP.resolve()!=STAMP
            or STAMP.read_text("ascii").strip()!=sha(MODULE)):
        raise ValueError("surface sampling kernel digest mismatch")
    lib=C.CDLL(str(MODULE))
    lib.pg_pair_surface.argtypes=[C.c_void_p,C.c_size_t]*5
    lib.pg_pair_surface.restype=C.c_int
    lib.pg_support_cells.argtypes=[C.c_void_p,C.c_size_t]*5
    lib.pg_support_cells.restype=C.c_int
    lib.pg_panel_areas.argtypes=[C.c_void_p,C.c_size_t]*4+[C.c_double]
    lib.pg_panel_areas.restype=C.c_int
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
    print("surface sampling kernel ready",MODULE.name,sha(MODULE))



def pair(args):
    return [v for x in args for v in (x.ctypes.data,x.size)]


def projected(images,pixels,shift):
    if LIB is None:raise RuntimeError("prepare surface sampler first")
    l,r=images
    if (any(a.shape!=(480,640) or a.dtype!=np.uint8 or not a.flags.c_contiguous for a in (l,r)) or
            pixels.ndim!=2 or pixels.shape[1]!=3 or pixels.dtype!=np.int32 or
            not pixels.flags.c_contiguous or not 1<=len(pixels)<=8192 or
            shift.shape!=(len(pixels)+1,) or shift.dtype!=np.float64 or not shift.flags.c_contiguous):
        raise ValueError("wrong_samples")
    out=np.empty((len(pixels),6),"d")
    rc=LIB.pg_pair_surface(*pair((l,r,pixels,shift,out)))
    if rc or not np.isfinite(out).all():raise ValueError("projection_out_of_bounds")
    return out.T


def sites(q,c,inside,cam,p,sd):
    if LIB is None:raise RuntimeError("prepare surface sampler first")
    if (any(x.shape!=(480,640) or not x.flags.c_contiguous for x in (q,c,inside)) or
            q.dtype!=np.uint16 or c.dtype!=np.uint8 or inside.dtype!=np.uint8):
        raise ValueError("wrong_depth")
    cal=np.ascontiguousarray([*cam,*p,sd],"d")
    scratch=np.empty(q.size,"i4")
    n=LIB.pg_support_cells(*pair((q,c,inside,cal,scratch)))
    if n<0:raise ValueError("invalid_calibration")
    if n<240:raise ValueError("sparse_desk")
    k=np.linspace(0,n-1,min(2400,n),dtype=int)
    return np.divmod(scratch[k].astype(int),q.shape[1])


from functools import lru_cache


@lru_cache(maxsize=1)
def probability():
    from scipy.special import owens_t,ndtr
    # The difference below has a finite, smooth limit at h=0. Both
    # angular contributions cancel there. Compute it once in double.
    t=np.arange(513)/64.
    ratio=t/t[1:,None]
    plane=np.zeros((513,513))
    plane[1:]=np.arctan(ratio)*(.5/np.pi)-owens_t(t[1:,None],ratio)
    x=np.arange(2049)/256.
    v=np.r_[plane.ravel(),ndtr(x),np.exp(-.5*x*x)/np.sqrt(2.*np.pi)]
    v.flags.writeable=False
    return v


def panel(points,vertices,blur):
    if LIB is None:raise RuntimeError("prepare area sampler first")
    pts=np.ascontiguousarray(points,"d")
    uv=np.ascontiguousarray(vertices,"d")
    if (pts.ndim!=2 or pts.shape[1]!=2 or not 1<=len(pts)<=32768 or
            uv.ndim!=3 or uv.shape[1:]!=(4,2) or not 1<=len(uv)<=3):
        raise ValueError("wrong_panel")
    out=np.empty((len(uv),len(pts),10),"d")
    rc=LIB.pg_panel_areas(*pair((pts,uv,probability(),out)),blur)
    if rc or not np.isfinite(out).all():raise ValueError("invalid_facets")
    return out


if __name__=="__main__":build()
