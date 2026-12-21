"""C++ current-frame localization. Does not estimate or synthesize volume."""
import ctypes as C
import hashlib,os,subprocess,tempfile
from pathlib import Path
import cv2
import numpy as np
from . import measure, panels, visible

HERE=Path(__file__).resolve()
SOURCE=HERE.with_name("face_v11.cpp")
ROOT=HERE.parents[2]
LOCAL=ROOT/".sim_out"/"v11"/"surface"
COMPILER=Path("D:/computer/mingw64/bin/g++.exe")
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
MODULE=LOCAL/("face_"+sha(SOURCE)[:20]+".dll")
STAMP=MODULE.with_suffix(".sha256")
LIB=None
ERRORS=("ok","invalid_roi","weak_anchor","multiple_depths","fragmented_surface","small_or_unstable",
        "silhouette","small_panel","weak_rims","few_points","wrong_component","unknown_exterior",
        "isolated_print","same_plane_outside","singular","native_failure")


def attach():
    global LIB
    if LIB is not None:return True
    if os.name!="nt" or C.sizeof(C.c_void_p)!=8 or not MODULE.exists():return False
    if (not STAMP.is_file() or MODULE.resolve()!=MODULE or STAMP.resolve()!=STAMP
            or STAMP.read_text("ascii").strip()!=sha(MODULE)):
        raise ValueError("face kernel digest mismatch")
    lib=C.CDLL(str(MODULE))
    for f in (lib.face_v11,lib.verify_v11):
        f.argtypes=[C.c_void_p,C.c_size_t]*4
        f.restype=C.c_int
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
    print("face kernel ready",MODULE.name,sha(MODULE))


def arrays(raw,cam,proposal):
    image=np.frombuffer(raw,"u1")
    panels.need(image.size==640*480*7 and image.flags.c_contiguous,"wrong_frame_size")
    intrinsics=np.array([cam[k] for k in measure.PARAMS],"d")
    bounds=[proposal[k] for k in ("x0","y0","x1","y1","z_mm")]
    panels.need(all(isinstance(i,(int,np.integer)) and -(1<<30)<i<(1<<30) for i in bounds),
                "invalid_roi")
    roi=np.array(bounds,"i")
    params=np.zeros(48,"d")
    panels.need(intrinsics.shape==(6,) and np.isfinite(intrinsics).all(),"bad_intrinsics")
    return image,intrinsics,roi,params


def call(f,*items):
    status=f(*(k for a in items for k in (a.ctypes.data,a.size)))
    if status==15:raise RuntimeError("face kernel internal error")
    if status:raise panels.Rejected(ERRORS[status])


def localize(raw,cam,proposal):
    if LIB is None:raise RuntimeError("attach first")
    try:
        panels.need(proposal is not None,"no_proposal")
        im,cal,bounds,x=arrays(raw,cam,proposal)
        call(LIB.face_v11,im,cal,bounds,x)
        corners=x[:12].reshape(4,3)
        l,r=(panels.project(corners,cam,e) for e in (0,1))
        panels.need(np.isfinite(l).all() and np.isfinite(r).all(),"invalid_corners")
        box=np.r_[l.min(0),l.max(0)]
        iou=visible.correspondence(box,proposal)
        panels.need(iou>=.5,"wrong_component")
        mask=cv2.fillConvexPoly(np.zeros((480,640),"u1"),np.int32(np.rint(l)),1)
        call(LIB.verify_v11,im,cal,x,mask)
        xyz=x[15:18]
        surf=dict(found=True,method="FPGA_front",roi=box.tolist(),uv=x[18:20].tolist(),
                  xyz=xyz.tolist(),range_mm=float(np.linalg.norm(xyz)))
        ext=[dict(inside=a,continues=b,farther=c) for a,b,c in x[26:38].reshape(-1,3).tolist()]
        dims=np.linalg.norm(corners[[1,3]]-corners[0],axis=1)
        plane=dict(left=l.tolist(),right=r.tolist(),corners=corners.tolist(),
            xyz=corners.mean(0).tolist(),normal=x[12:15].tolist(),observed=dims.tolist(),n=int(x[20]),
            coverage=float(x[24]),inlier_fraction=float(x[25]),sigma_px=float(x[22]),
            exterior=ext,proposal_iou=iou,thickness_observed=False)
        return dict(surface=surf,plane=plane,reason="verified_proposal",box=None)
    except panels.Rejected as e:
        return dict(surface=dict(found=False,reason=str(e)),reason=str(e),box=None)


def current(f,geom):
    # The caller must use a complete CRC/profile-checked hardware frame.
    geom.identity(f)
    meta=measure.describe(f)
    cert=f["certificate"]
    if meta["dim"] or cert["loc_error"] or not cert["loc_ok"]:
        return dict(reason="dim" if meta["dim"] else "locator_error",surface=dict(found=False),box=None)
    return localize(f["raw"],measure.camera(geom),meta["hw"])
