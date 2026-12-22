"""Calibrated two-coefficient upright search. One exposure, no inferred pixels."""
import ctypes as C
from pathlib import Path
import hashlib,os,subprocess,tempfile
import numpy as np
from . import crease_native as cn,measure,roof_contract,carton_now,visibility

SOURCES=(Path(__file__).with_name("wall_kernel.cpp"),*cn.SOURCES)
TAG=hashlib.sha256("".join(map(cn.base.sha,SOURCES)).encode("ascii")).hexdigest()
MODULE=cn.base.LOCAL/("wall_"+TAG[:20]+".dll")
STAMP=MODULE.with_suffix(".sha256")
LIB=None
FIELDS=("points","rank","pool","region","refit","inliers","band","residual","tilt","mx","my",
        "left","right","top","scale","cosine","mode","accepted")


def attach():
    global LIB
    if LIB is not None:return True
    if os.name!="nt" or C.sizeof(C.c_void_p)!=8 or not MODULE.exists():return False
    if (not STAMP.is_file() or MODULE.resolve()!=MODULE or STAMP.resolve()!=STAMP or
            STAMP.read_text("ascii").strip()!=cn.base.sha(MODULE)):
        raise ValueError("wall kernel digest mismatch")
    lib=C.CDLL(str(MODULE))
    lib.upright_wall.argtypes=[C.c_void_p,C.c_size_t]*3+[C.c_int]
    lib.upright_wall.restype=C.c_int
    LIB=lib
    return True


def build():
    if os.name!="nt" or C.sizeof(C.c_void_p)!=8:raise RuntimeError("Windows x64 required")
    cn.base.LOCAL.mkdir(exist_ok=True,parents=True)
    if not MODULE.exists():
        with tempfile.TemporaryDirectory(dir=cn.base.LOCAL) as td:
            out=Path(td)/MODULE.name
            subprocess.run([cn.COMPILER,"-O3","-std=c++17","-Wall","-Wextra","-Werror","-ffp-contract=off",
                     "-static","-shared","-Wl,--no-insert-timestamp",SOURCES[0],"-o",out],check=True,timeout=150)
            tag=cn.base.sha(out)
            out.rename(MODULE)
            with STAMP.open("x",encoding="ascii") as h:h.write(tag+"\n")
    if not attach():raise RuntimeError("wall kernel unavailable")
    print("Upright vote kernel ready",MODULE.name,cn.base.sha(MODULE))


def integrated(raw,cam,mode=1):
    if LIB is None:raise RuntimeError("build upright kernel first")
    blob=np.frombuffer(raw,"u1")
    coeff=np.asarray([cam[k] for k in measure.PARAMS],"d")
    out=np.zeros(286+len(FIELDS),"d")
    if (blob.shape!=(640*480*7,) or coeff.shape!=(6,) or not np.isfinite(coeff).all() or mode not in (0,1)):
        raise ValueError("invalid measurement input")
    rc=LIB.upright_wall(*(v for a in (blob,coeff,out) for v in (a.ctypes.data,a.size)),int(mode))
    if (not 0<=rc<len(cn.base.ERRORS) or rc in (1,15) or not np.isfinite(out).all()
            or (not rc)!=(out[71]==2.) or (not rc)!=(out[-1]==1.) or not 0<=out[244]<len(cn.base.ERRORS)):
        raise RuntimeError("inconsistent upright estimate")
    return rc,out


def valid(proof):
    import math
    try:
        if set(proof)!=set(FIELDS) or not all(type(a) in (int,float) and math.isfinite(a)
                                             for a in proof.values()):return False
        n,i,g,s,k,h,b,r,t,x,y,l,u,p,a,q,m,ok=(proof[f] for f in FIELDS)
        return (all(v==int(v) for v in (n,i,g,s,k,h)) and
                1<=i<=4 and 320*240>=n>=g>=s>=32 and n>=k>=32 and k>=h>.58*k and
                .15<=b<=.60 and .06<=r<=.60 and 0<=t<.25 and .16<x<.84 and .16<y<.84 and
                min(u-l,p)>16*a>0. and .18<q<=1.+1.e-12 and m in (0,1) and ok==1.)
    except (KeyError,TypeError,ValueError,OverflowError):return False


def camera(meta,raw,mode=1):
    if meta["dim"] or not meta["loc_ok"] or meta["loc_error"]:
        return dict(method="carton",engine="native_roof",reason="dim" if meta["dim"] else "locator_fault")
    cam=meta["cam"]
    rc,out=integrated(raw,cam,mode)
    v=dict(cn.decode(cam,rc,out[:245],raw),engine="native_roof",proposal="upright_votes")
    if rc:return v
    if out[276]:v.update(crossing=dict(zip(roof_contract.CROSSING,out[261:277].tolist(),strict=True)))
    if out[285]:v.update(stripe=dict(zip(roof_contract.STRIPE,out[277:286].tolist(),strict=True)))
    v.update(wall=dict(zip(FIELDS,out[286:].tolist(),strict=True)),roof_mode="direct")
    if not (valid(v["wall"]) and roof_contract.valid_record(v)):raise RuntimeError("bad upright evidence")
    return visibility.check(v,cam,carton_now.decoded(raw))


if __name__=="__main__":build()
