"""Wide desk sampling and multi-peak stereo measurements."""
import ctypes as C
from pathlib import Path
import hashlib,os,subprocess,tempfile
import numpy as np
from . import crease_native as cn,measure,roof_contract,carton_now,visibility,wall_native as wn

SOURCES=(Path(__file__).with_name("support_vote.cpp"),*wn.SOURCES)
TAG=hashlib.sha256("".join(map(cn.base.sha,SOURCES)).encode("ascii")).hexdigest()
MODULE=cn.base.LOCAL/("vote_"+TAG[:20]+".dll")
STAMP=MODULE.with_suffix(".sha256")
LIB=None
FIELDS=("sparse","supported","lower","columns","rows","tiles","cosine","drift","starts",
        "fitted","selection","height_range","depth_range","foot","scale","residual","lid_tiles","accepted")


def attach():
    global LIB
    if LIB is not None:return True
    if os.name!="nt" or C.sizeof(C.c_void_p)!=8 or not MODULE.exists():return False
    if (not STAMP.is_file() or MODULE.resolve()!=MODULE or STAMP.resolve()!=STAMP or
            STAMP.read_text("ascii").strip()!=cn.base.sha(MODULE)):
        raise ValueError("wall kernel digest mismatch")
    lib=C.CDLL(str(MODULE))
    lib.fitted_wall.argtypes=[C.c_void_p,C.c_size_t]*3+[C.c_int]
    lib.fitted_wall.restype=C.c_int
    lib.inspect_walls.argtypes=lib.fitted_wall.argtypes
    lib.inspect_walls.restype=C.c_int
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
    print("Contrast and support kernel ready",MODULE.name,cn.base.sha(MODULE))


def integrated(raw,cam,mode=1,*,trace=False):
    if LIB is None:raise RuntimeError("build upright kernel first")
    blob=np.frombuffer(raw,"u1")
    coeff=np.asarray([cam[k] for k in measure.PARAMS],"d")
    out=np.zeros(4*48 if trace else 304+len(FIELDS),"d")
    if (blob.shape!=(640*480*7,) or coeff.shape!=(6,) or not np.isfinite(coeff).all() or mode not in ((2,3,4,5,6) if trace else (0,1,2,3,4,5,6))):
        raise ValueError("invalid measurement input")
    fn=LIB.inspect_walls if trace else LIB.fitted_wall
    rc=fn(*(v for a in (blob,coeff,out) for v in (a.ctypes.data,a.size)),int(mode))
    if trace:
        if rc in (1,15) or not 0<=rc<len(cn.base.ERRORS) or not np.isfinite(out).all():
            raise RuntimeError("invalid trace")
        return rc,out.reshape(4,48)
    if (not 0<=rc<len(cn.base.ERRORS) or rc in (1,15) or not np.isfinite(out).all()
            or (not rc)!=(out[71]==2.) or (not rc)!=(out[-1]==1.) or not 0<=out[244]<len(cn.base.ERRORS)):
        raise RuntimeError("inconsistent upright estimate")
    return rc,out


def valid(proof):
    import math
    try:
        if set(proof)!=set(FIELDS) or not all(type(a) in (int,float) and math.isfinite(a)
                                             for a in proof.values()):return False
        n,v,k,x,y,t,c,d,p,q,i,z,w,h,s,e,g,a=(proof[f] for f in FIELDS)
        if not all(b==int(b) for b in (n,v,k,x,y,t,p,q,i,g)):return False
        if n==0:
            if any((v,k,x,y,t,c,d)):return False
        elif not (215<=n<=4800 and n>=v>=max(.12*n,96) and v>=k>=48 and
              5<=t<=20 and 0<x<32 and int(x)&3 and int(x)&24 and 0<y<16 and int(y)&7 and int(y)&8
              and .995<c<=1.+1.e-12 and 0<=d<.08):return False
        return (7>=p>=q>=1 and 0<=i<p and 0.<=max(z,w)<=2. and min(z,w)>=0. and
                s>0 and .06<=e<=.6 and g>=4 and a==1.)
    except (KeyError,TypeError,ValueError,OverflowError):return False


SIDE=("visible_px","direction","sampled","known","winning","bands","median_px","confirmed",
      "tested","solutions","corner_gap")


def side_supported(proof):
    import math
    try:
        if set(proof)!=set(SIDE) or not all(type(a) in (int,float) and math.isfinite(a)
                                             for a in proof.values()):return False
        w,k,n,g,h,b,e,f,a,c,t=(proof[j] for j in SIDE)
        if (min(w,n,g,h,e,b,t)<0. or not all(d==int(d) for d in (n,g,h,b,c)) or
            not 1<=c<=4 or t>2. or (c==1 and t) or a!=1 or k not in (-1,0,1)):return False
        if w<8.:return not any((n,g,h,b,e,f)) and (w==0 or k!=0)
        return (f==1. and k!=0 and 640*480>=n>=g>=h>=24 and
                g>=.25*n and h*2>g and 3<=b<=4 and e<1.)
    except (KeyError,TypeError,ValueError,OverflowError):return False


def supported(v):
    try:
        w=v["wall"]
        sf=v["support_fit"]
        return (v["proposal"]=="upright_votes" and v["engine"]=="native_roof" and
                wn.valid(w) and valid(sf) and side_supported(v["return_face"]) and
                w["residual"]==sf["residual"] and w["scale"]==sf["scale"] and
                w["mode"]==1 and v["roof_mode"]=="direct" and roof_contract.valid_record(v))
    except (KeyError,TypeError,ValueError,OverflowError):return False


def guided(result,out,cam,data):
    from . import surface_hint
    if result.get("box") or out[66]!=1.:return result
    if out[71]>=1.:
        polygon=out[:12].reshape(4,3)[[0,2,3,1]]
    else:
        # Only show a guidance region. Extrapolated extents are never a
        # measured face. Suppress generic panels without a depth conflict.
        o,u,d=out[102:105],out[105:108],out[60:63]
        a,b,h=out[297:300]
        if o[2]<=0. or h<=0. or a>=b:return result
        polygon=np.asarray([o+a*u,o+b*u,o+b*u+h*d,o+a*u+h*d])
    hint=surface_hint.guide(polygon,cam,data)
    if not hint or not hint["near"] or not surface_hint.checked(hint):return result
    # If a foreground layer cuts into a measured plane, do not show its
    # potentially clipped width. The helper has no 3-D output fields.
    if result["reason"]=="occluded_carton":return dict(result,guide=hint)
    return dict(method="carton",engine=result["engine"],reason="near_surface",
                failed_stage=result["reason"],guide=hint)


def camera(meta,raw,mode=1):
    if meta["dim"] or not meta["loc_ok"] or meta["loc_error"]:
        return dict(method="carton",engine="native_roof",reason="dim" if meta["dim"] else "locator_fault")
    cam=meta["cam"]
    rc,out=integrated(raw,cam,mode)
    v=dict(cn.decode(cam,rc,out[:245],raw),engine="native_roof",proposal="upright_votes")
    if rc:
        if mode>=5 and out[66]==1.:return guided(v,out,cam,carton_now.decoded(raw))
        return v
    if out[276]:v.update(crossing=dict(zip(roof_contract.CROSSING,out[261:277].tolist(),strict=True)))
    if out[285]:v.update(stripe=dict(zip(roof_contract.STRIPE,out[277:286].tolist(),strict=True)))
    v.update(wall=dict(zip(wn.FIELDS,out[286:304].tolist(),strict=True)),roof_mode="direct",
             support_fit=dict(zip(FIELDS,out[304:].tolist(),strict=True)))
    if not (wn.valid(v["wall"]) and valid(v["support_fit"]) and roof_contract.valid_record(v)):raise RuntimeError("bad upright evidence")
    if mode>=5:
        v["return_face"]=dict(zip(SIDE,out[245:256].tolist(),strict=True))
        if not supported(v):raise RuntimeError("inconsistent side evidence")
    data=carton_now.decoded(raw)
    confirmed=visibility.check(v,cam,data)
    return guided(confirmed,out,cam,data) if mode>=5 and not confirmed.get("box") else confirmed


if __name__=="__main__":build()
