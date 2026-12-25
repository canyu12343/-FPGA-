"""Fast implementation of the same optical strip integration and hardware witness."""
import ctypes as C
import hashlib,os,subprocess,tempfile
from pathlib import Path
import numpy as np
HERE=Path(__file__).resolve()
SOURCE=HERE.with_name("optical_table.cpp")
ROOT=HERE.parents[3]
LOCAL=ROOT/".sim_out"/"v11"/"profiles"
COMPILER=Path("D:/computer/mingw64/bin/g++.exe")
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
MODULE=LOCAL/("table_"+sha(SOURCE)[:20]+".dll")
STAMP=MODULE.with_suffix(".sha256")
LIB=None


def attach():
    global LIB
    if LIB is not None:return True
    if os.name!="nt" or C.sizeof(C.c_void_p)!=8 or not MODULE.exists():return False
    if (not STAMP.is_file() or MODULE.resolve()!=MODULE or STAMP.resolve()!=STAMP
            or STAMP.read_text("ascii").strip()!=sha(MODULE)):
        raise ValueError("optical table kernel digest mismatch")
    lib=C.CDLL(str(MODULE))
    for proc in (lib.table_v11,lib.solid_v11):
        proc.argtypes=[C.c_void_p,C.c_size_t]*4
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
    print("optical table kernel ready",MODULE.name,sha(MODULE))



def pair(args):
    return [v for x in args for v in (x.ctypes.data,x.size)]


class Profile:
    def __init__(self,sigma,noise,texture):
        from scipy.special import ndtr
        if LIB is None:raise RuntimeError("optical table not loaded")
        if not (.38<sigma<1.95 and 1.<=noise<=48. and 0.<=texture<=255.):
            raise ValueError("invalid_optics")
        # Per-eye Hermite coefficients. These depend solely on
        # blur, empty-image noise and foreground variation, never on a size.
        n=256
        z=np.arange(-10*n,10*n+1,dtype=np.float64)/n
        a=ndtr(z)
        density=np.exp(-.5*z*z)/np.sqrt(2*np.pi)
        var=noise**2+np.square(a*texture)
        inverse=1./var
        slope=(2.*texture**2)*a*density*inverse/n
        self.tab=np.column_stack((a,density,inverse,np.log(var),
                                  density/n,-z*density/n,-slope*inverse,slope))
        self.cfg=np.asarray([sigma,1./(noise*noise+texture*texture*.25)],np.float64)
        self.cfg.flags.writeable=self.tab.flags.writeable=False

    def estimate(self,lines):
        a=np.ascontiguousarray(lines,dtype=np.float64)
        if a.ndim!=3 or a.shape[1:]!=(13,4) or not 1<=len(a)<=4096:
            raise ValueError("invalid_line_samples")
        b=np.empty((len(a),5),dtype=np.float64)
        rc=LIB.table_v11(*pair((a,self.cfg,self.tab,b)))
        if rc or not np.isfinite(b).all():raise ValueError("invalid_optics")
        return b


def witness(box,planes,cam):
    from .panels import need
    if LIB is None:raise RuntimeError("optical table not loaded")
    q,c=planes[2:]
    need(q.ndim==2 and q.shape==c.shape and q.dtype==np.uint16 and c.dtype==np.uint8,"invalid_depth")
    q,c=np.ascontiguousarray(q),np.ascontiguousarray(c)
    pts=np.array(box["corners"],float)
    axes=pts[[1,2,4]]-pts[0]
    length=np.linalg.norm(axes,axis=1)
    need(pts.shape==(8,3) and min(length)>0,"bad_solid")
    u=axes/length[:,None]
    inside=pts.mean(0)@u.T
    uv=np.array(box["left"])
    lo,hi=np.floor(uv.min(0)),np.ceil(uv.max(0))
    setup=np.r_[q.shape[1],q.shape[0],lo,hi,cam["fx"],cam["fy"],cam["cx"],cam["cy"],
          cam["fx"]*cam["baseline_mm"],cam["d_cx"],u.ravel(),inside-.5*length,inside+.5*length]
    out=np.empty(4,"d")
    rc=LIB.solid_v11(*pair((q,c,setup,out)))
    need(rc!=2,"unconfirmed_planes")
    need(rc!=3,"depth_conflict")
    need(rc==0 and np.isfinite(out).all(),"invalid_depth")
    return dict(trusted=int(out[0]),agree=int(out[1]),cells=int(out[2]),median_px=float(out[3]))


if __name__=="__main__":build()
