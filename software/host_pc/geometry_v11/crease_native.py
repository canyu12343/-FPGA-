"""Native optical side-wall refinement after a complete same-exposure observation."""
import ctypes as C
from pathlib import Path
import hashlib,os,subprocess,tempfile
import numpy as np
from . import measure,panels,carton_now,parcel_route,parcel_native as base,side_profile as profile,roof_contract
from .panels import need

SOURCES=(Path(__file__).with_name("roof_kernel.cpp"),Path(__file__).with_name("crease_kernel.cpp"),base.SOURCE)
COMPILER=base.COMPILER
TAG=hashlib.sha256("".join(map(base.sha,SOURCES)).encode("ascii")).hexdigest()
MODULE=base.LOCAL/("crease_"+TAG[:20]+".dll")
STAMP=MODULE.with_suffix(".sha256")
LIB=None


def attach():
    global LIB
    if LIB is not None:return True
    if os.name!="nt" or C.sizeof(C.c_void_p)!=8 or not MODULE.exists():return False
    if (not STAMP.is_file() or MODULE.resolve()!=MODULE or STAMP.resolve()!=STAMP or
            STAMP.read_text("ascii").strip()!=base.sha(MODULE)):
        raise ValueError("crease kernel digest mismatch")
    lib=C.CDLL(str(MODULE))
    for fn in (lib.fit_profiles,lib.confirm_crease):
        fn.argtypes=[C.c_void_p,C.c_size_t]*4
        fn.restype=C.c_int
    for fn in (lib.integrated_crease,lib.integrated_roof):
        fn.argtypes=[C.c_void_p,C.c_size_t]*3
        fn.restype=C.c_int
    LIB=lib
    return True


def build():
    if os.name!="nt" or C.sizeof(C.c_void_p)!=8:raise RuntimeError("Windows x64 required")
    base.LOCAL.mkdir(exist_ok=True,parents=True)
    if not MODULE.exists():
        with tempfile.TemporaryDirectory(dir=base.LOCAL) as td:
            out=Path(td)/MODULE.name
            subprocess.run([COMPILER,"-O3","-std=c++17","-Wall","-Wextra","-Werror","-ffp-contract=off",
                     "-static","-shared","-Wl,--no-insert-timestamp",SOURCES[0],"-o",out],check=True,timeout=150)
            tag=base.sha(out)
            out.rename(MODULE)
            with STAMP.open("x",encoding="ascii") as h:h.write(tag+"\n")
    if not attach():raise RuntimeError("crease kernel unavailable")
    print("crease kernel ready",MODULE.name,base.sha(MODULE))


def invoke(func,*args):
    rc=func(*(v for a in args for v in (a.ctypes.data,a.size)))
    if not 0<=rc<len(base.ERRORS) or rc in (1,15) or not np.isfinite(args[-1]).all():
        raise RuntimeError("invalid crease kernel input or result")
    need(rc==0,base.ERRORS[rc])


def fit(data,*,blur=None,fold=True,extended=True):
    if LIB is None:raise RuntimeError("attach crease kernel first")
    x,y,gap,scale,over,frac=data
    need(fold and extended and x.ndim==1 and y.shape==(2,len(x)) and
         np.shape(over)==np.shape(frac)==np.shape(gap)==(2,),"invalid_pair")
    inputs=np.asarray([*over,*frac,0. if blur is None else blur],"d")
    out=np.zeros(7,"d")
    invoke(LIB.fit_profiles,np.ascontiguousarray(x,"d"),np.ascontiguousarray(y,"d"),inputs,out)
    return dict(change=float(out[0]*scale),shift=float(out[0]),alpha=float(out[1]),
        blur=float(out[2]),gap=gap.tolist(),rmse=float(out[3]),worst=float(out[4]),
        margin=float(out[5]),cost=float(out[6]))


def confirm(raw,cam,pts):
    if LIB is None:raise RuntimeError("attach crease kernel first")
    blob=np.frombuffer(raw,"u1")
    inputs=np.array([cam[k] for k in measure.PARAMS],"d")
    points=np.ascontiguousarray(pts,"d")
    need(points.shape==(8,3) and len(blob)==640*480*7,"invalid_payload")
    x=np.zeros(112,"d")
    invoke(LIB.confirm_crease,blob,inputs,points,x)
    return dict(face_support=int(x[27]),
        depth_proof=dict(trusted=int(x[40]),agree=int(x[41]),cells=int(x[42]),median_px=float(x[43])),
        relief=dict(points=int(x[44]),separated=int(x[45]),wins=int(x[46]),cells=int(x[47])),
        lid=dict(known=int(x[48]),agree=int(x[49]),cells=int(x[50]),rear_cells=int(x[51]),
                 farther=float(x[52]),median_px=float(x[53])))


def corrected(value,cam,raw):
    """Keep the exact input pose, except for the two re-observed horizontal endpoints."""
    need(value["engine"]=="native_boundary" and value["reason"]=="verified_carton" and
         value.get("box") and not value["box"]["accuracy_verified"],"wrong_source")
    pts,dims,info=profile.review(value["box"],carton_now.decoded(raw),cam,solver=fit)
    box=measure.geometry(dims,pts,cam)
    proof=confirm(raw,cam,pts)
    face=pts[[0,2,3,1]]
    xy=panels.project(face,cam)
    xyz=face.mean(0)
    roi=np.r_[np.floor(xy.min(0)),np.ceil(xy.max(0))].astype(int)
    plane=dict(corners=face.tolist(),left=xy.tolist(),right=panels.project(face,cam,1).tolist(),
               xyz=xyz.tolist(),observed=dims[[0,2]].tolist())
    return dict(value,box=box,engine="native_crease",plane=plane,
                surface=dict(found=True,roi=roi.tolist(),xyz=xyz.tolist(),uv=panels.project(xyz,cam).tolist(),
                    range_mm=float(np.linalg.norm(xyz))),edges=info,**proof)


def refine(v,cam,raw):
    if v.get("engine")!="native_boundary" or not v.get("box"):return v
    try:return corrected(v,cam,raw)
    except measure.NUMERIC as exc:
        # An ambiguous photometric profile cannot rewrite a verified Q6 fit.
        return dict(v,profile_reason=str(exc)[:64])


def integrated(raw,cam,*,roof=False):
    if LIB is None:raise RuntimeError("attach crease kernel first")
    blob=np.frombuffer(raw,"u1")
    coeff=np.asarray([cam[k] for k in measure.PARAMS],"d")
    out=np.zeros(286 if roof else 245,"d")
    if blob.shape!=(640*480*7,) or coeff.shape!=(6,) or not np.isfinite(coeff).all():
        raise ValueError("invalid measurement input")
    op=LIB.integrated_roof if roof else LIB.integrated_crease
    rc=op(*(v for a in (blob,coeff,out) for v in (a.ctypes.data,a.size)))
    if not 0<=rc<len(base.ERRORS) or rc in (1,15) or not np.isfinite(out).all():
        raise RuntimeError("invalid optical result")
    if (not rc)!=(out[71]==2.) or not 0<=out[244]<len(base.ERRORS):
        raise RuntimeError("inconsistent status")
    if roof and out[260] and rc:raise RuntimeError("inconsistent roof status")
    return rc,out


def describe(cam,rc,x):
    """Decode both complete and face-only outcomes of the sealed detector."""
    result=dict(method="carton",engine="native_crease",
                reason=base.ERRORS[rc] if rc else "verified_carton")
    if x[71]<1:return result
    pts=x[:24].reshape(8,3)
    face=pts[[0,2,3,1]]
    xy=panels.project(face,cam)
    xyz=face.mean(0)
    roi=np.r_[np.floor(xy.min(0)),np.ceil(xy.max(0))].astype(int)
    result.update(proposal="light",face_support=int(x[27]),
        plane=dict(corners=face.tolist(),left=xy.tolist(),right=panels.project(face,cam,1).tolist(),
                   xyz=xyz.tolist(),observed=x[24:26].tolist()),
        surface=dict(found=True,roi=roi.tolist(),xyz=xyz.tolist(),uv=panels.project(xyz,cam).tolist(),
                     range_mm=float(np.linalg.norm(xyz))))
    if rc:return result
    return dict(result,box=measure.geometry(x[[24,26,25]],pts,cam),
        folds=dict(tried=int(x[87]),accepted=int(x[90]),chosen=int(x[88]),height=float(x[89]),
             paired=bool(x[91]),height_change=float(x[92]),depth_change=float(x[93]),
             ridge_gap=float(x[94]),witness_gap=float(x[95])),
        checks=dict(foot_offset=float(x[29]),lid_fit=dict(tiles=int(x[36]),correction=float(x[37]),
             mad=float(x[38]),rear_support=float(x[34]),mm_per_image_pixel=float(x[33]))),
        depth_proof=dict(trusted=int(x[40]),agree=int(x[41]),cells=int(x[42]),median_px=float(x[43])),
        relief=dict(points=int(x[44]),separated=int(x[45]),wins=int(x[46]),cells=int(x[47])),
        lid=dict(known=int(x[48]),agree=int(x[49]),cells=int(x[50]),rear_cells=int(x[51]),
                 farther=float(x[52]),median_px=float(x[53])))


def camera(meta,raw,*,roof=False):
    engine="native_roof" if roof else "native_crease"
    if meta["dim"] or not meta["loc_ok"] or meta["loc_error"]:
        return dict(method="carton",engine=engine,reason="dim" if meta["dim"] else "locator_fault")
    cam=meta["cam"]
    rc,out=integrated(raw,cam,roof=roof)
    result=dict(decode(cam,rc,out[:245],raw),engine=engine)
    if roof and not rc:
        if out[276]:
            result.update(crossing=dict(zip(roof_contract.CROSSING,out[261:277].tolist(),strict=True)))
        if out[285]:
            result.update(stripe=dict(zip(roof_contract.STRIPE,out[277:286].tolist(),strict=True)))
        if out[260]:
            proof=dict(zip(roof_contract.FIELDS,out[245:261].tolist(),strict=True))
            if not roof_contract.supported(proof):raise RuntimeError("incomplete roof evidence")
            lid=result["lid"]
            if lid["cells"]<5 or lid["median_px"]>=1. or lid["farther"]<=.5:
                result=dict(describe(cam,0,out[:112]),engine=engine,profile_reason="aligned_roof",
                            crossing=result["crossing"])
            result.update(roof_proof=proof,roof_mode="recovered")
        else:result.update(roof_mode="direct")
        if not roof_contract.valid_record(result):raise RuntimeError("bad roof support")
    return result


def decode(cam,rc,x,raw):
    original=x[:112]
    candidate=x[112:224]
    if rc:return describe(cam,rc,original)
    if not x[-1]:
        edges=[]
        try:
            for i,row in enumerate(x[224:244].reshape(2,10)):
                info=dict(zip(("shift","alpha","blur","rmse","worst","margin","cost"),row[:7].tolist()))
                info.update(gap=row[7:9].tolist(),change=float(row[9]))
                if abs(row[0])>2.75:
                    info["support"]=profile.depth_side(candidate[:24].reshape(8,3),
                                    carton_now.decoded(raw),cam,i)
                edges.append(info)
            return dict(describe(cam,0,candidate),edges=edges)
        except measure.NUMERIC as e:reason=str(e)[:64]
    else:reason=base.ERRORS[int(x[-1])]
    return dict(describe(cam,0,original),profile_reason=reason)


def solve(meta,raw,*,roof=False):
    v=camera(meta,raw,roof=roof)
    if not parcel_route.needs_search(v):return v
    return parcel_route.choose(v,carton_now.analyze(meta,carton_now.decoded(raw)))


if __name__=="__main__":build()
