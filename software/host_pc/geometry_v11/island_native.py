"""Independent Q6 proposal when the optical detector found no verified face."""
import ctypes as C
from pathlib import Path
import hashlib,os,subprocess,tempfile
import numpy as np
from . import crease_native as cn,measure,roof_contract,parcel_route,carton_now,visibility

SOURCES=(Path(__file__).with_name("island_kernel.cpp"),*cn.SOURCES)
TAG=hashlib.sha256("".join(map(cn.base.sha,SOURCES)).encode("ascii")).hexdigest()
MODULE=cn.base.LOCAL/("island_"+TAG[:20]+".dll")
STAMP=MODULE.with_suffix(".sha256")
LIB=None
FIELDS=("failure","candidates","cells","interior","area","left","top","right","bottom","overlap",
        "coverage","support","points","tiles","rear","error_px","farther","front_top","columns","spread","accepted")


def attach():
    global LIB
    if LIB is not None:return True
    if os.name!="nt" or C.sizeof(C.c_void_p)!=8 or not MODULE.exists():return False
    if (not STAMP.is_file() or MODULE.resolve()!=MODULE or STAMP.resolve()!=STAMP or
            STAMP.read_text("ascii").strip()!=cn.base.sha(MODULE)):
        raise ValueError("island kernel digest mismatch")
    lib=C.CDLL(str(MODULE))
    lib.integrated_island.argtypes=[C.c_void_p,C.c_size_t]*3
    lib.integrated_island.restype=C.c_int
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
    if not attach():raise RuntimeError("island kernel unavailable")
    print("Q6 proposal kernel ready",MODULE.name,cn.base.sha(MODULE))


def integrated(raw,cam):
    if LIB is None:raise RuntimeError("build the Q6 proposal kernel first")
    blob=np.frombuffer(raw,"u1")
    coeff=np.asarray([cam[k] for k in measure.PARAMS],"d")
    out=np.zeros(286+len(FIELDS),"d")
    if blob.shape!=(640*480*7,) or coeff.shape!=(6,) or not np.isfinite(coeff).all():
        raise ValueError("invalid measurement input")
    rc=LIB.integrated_island(*(v for a in (blob,coeff,out) for v in (a.ctypes.data,a.size)))
    if not 0<=rc<len(cn.base.ERRORS) or rc in (1,15) or not np.isfinite(out).all():
        raise RuntimeError("invalid optical result")
    if ((not rc)!=(out[71]==2.) or not 0<=out[244]<len(cn.base.ERRORS) or
            (rc and (out[260] or out[-1])) or (not rc and bool(out[286])!=bool(out[-1]))):
        raise RuntimeError("inconsistent optical result")
    return rc,out


def valid_proposal(d):
    import math
    try:
        if not isinstance(d,dict) or set(d)!=set(FIELDS) or not all(type(x) in (int,float) and math.isfinite(x) for x in d.values()):
            return False
        f,n,c,i,a,x,y,r,b,u,v,s,p,t,l,e,k,q,m,w,ok=[d[z] for z in FIELDS]
        if any(z!=int(z) for z in (f,n,c,i,a,s,p,t,l,m)):return False
        if m==0:
            if q!=y or w!=0:return False
        elif not (10<=m<=19 and y+4<q<b-18 and 0<=w<=.12*(b-y)):return False
        return (1<f<len(cn.base.ERRORS) and f not in (15,16) and 1<=n<=532 and 64<=c<=a<=213*160 and
            2*c>=a and 5*i>=4*c and i<=c and 0<x<r<640 and 0<y<b<480 and min(r-x,b-y)>=18 and
            .65<u<=1. and .6<v<=1. and 640*480>=p>=s>=max(40,.55*p) and 5<=t<=8 and 2<=l<=4 and
            0.<=e<1. and .5<k<=1. and ok==1)
    except (KeyError,TypeError,ValueError,OverflowError):return False


def valid_record(result):
    """Require that the proposal and the final re-observed lid are the same fit."""
    try:
        detail=result["island"]
        lid=result["lid"]
        return (result["proposal"]=="q6_island" and result["engine"]=="native_roof"
            and valid_proposal(detail) and result["face_support"]==detail["support"]
            and lid["cells"]==detail["tiles"] and lid["rear_cells"]==detail["rear"]
            and lid["median_px"]==detail["error_px"] and lid["farther"]==detail["farther"]
            and "crossing" in result and roof_contract.valid_record(result))
    except (KeyError,TypeError):return False


def camera(meta,raw):
    if meta["dim"] or not meta["loc_ok"] or meta["loc_error"]:
        return dict(method="carton",engine="native_roof",reason="dim" if meta["dim"] else "locator_fault")
    cam=meta["cam"]
    rc,out=integrated(raw,cam)
    result=dict(cn.decode(cam,rc,out[:245],raw),engine="native_roof")
    if rc:return result
    if out[276]:result.update(crossing=dict(zip(roof_contract.CROSSING,out[261:277].tolist(),strict=True)))
    if out[285]:result.update(stripe=dict(zip(roof_contract.STRIPE,out[277:286].tolist(),strict=True)))
    if out[260]:
        proof=dict(zip(roof_contract.FIELDS,out[245:261].tolist(),strict=True))
        if not roof_contract.supported(proof):raise RuntimeError("incomplete roof evidence")
        lid=result["lid"]
        if lid["cells"]<5 or lid["median_px"]>=1. or lid["farther"]<=.5:
            result=dict(cn.describe(cam,0,out[:112]),engine="native_roof",profile_reason="aligned_roof",
                        crossing=result["crossing"])
        result.update(roof_proof=proof,roof_mode="recovered")
    else:result.update(roof_mode="direct")
    if not roof_contract.valid_record(result):raise RuntimeError("bad roof support")
    if out[-1]:
        evidence=dict(zip(FIELDS,out[286:].tolist(),strict=True))
        # Full rear transition evidence is mandatory on this alternative.
        # A failed optical comparison must not become a new measurement.
        if "crossing" not in result or ("edges" not in result and not out[244]):
            return dict(method="carton",engine="native_roof",reason=cn.base.ERRORS[int(out[286])])
        result.update(proposal="q6_island",island=evidence)
        if not valid_record(result):raise RuntimeError("invalid Q6 proposal")
    return visibility.check(result,cam,carton_now.decoded(raw))


def solve(meta,raw):
    primary=camera(meta,raw)
    if primary["reason"]=="occluded_carton" or not parcel_route.needs_search(primary):return primary
    frames=carton_now.decoded(raw)
    original=parcel_route.choose(primary,carton_now.analyze(meta,frames))
    return visibility.check(original,meta["cam"],frames)
