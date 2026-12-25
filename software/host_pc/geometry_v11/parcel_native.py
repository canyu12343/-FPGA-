"""Direct per-frame parcel fit. Requires profile-verified, seven-byte OSC9 pixels."""
import ctypes as C
import hashlib,os,subprocess,tempfile
from pathlib import Path
import numpy as np
from . import measure, panels

HERE=Path(__file__).resolve()
SOURCE=HERE.with_name("parcel_kernel.cpp")
ROOT=HERE.parents[3]
LOCAL=ROOT/".sim_out"/"v11"/"parcel"
COMPILER=Path("D:/computer/mingw64/bin/g++.exe")
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
MODULE=LOCAL/("parcel_"+sha(SOURCE)[:20]+".dll")
STAMP=MODULE.with_suffix(".sha256")
LIB=None
ERRORS=("ok","invalid_roi","weak_anchor","multiple_depths","fragmented_surface","small_or_unstable",
        "silhouette","small_panel","weak_rims","few_points","no_face","unknown_exterior",
        "isolated_print","flat_or_unverified","singular","native_failure","too_little_table",
        "not_vertical","sparse_lid","clipped_stereo","unsupported_contact","ambiguous_rear",
        "unverified_rear","interior_stripe")


def attach():
    global LIB
    if LIB is not None:return True
    if os.name!="nt" or C.sizeof(C.c_void_p)!=8 or not MODULE.exists():return False
    if (not STAMP.is_file() or MODULE.resolve()!=MODULE or STAMP.resolve()!=STAMP
            or STAMP.read_text("ascii").strip()!=sha(MODULE)):
        raise ValueError("parcel kernel digest mismatch")
    lib=C.CDLL(str(MODULE))
    lib.parcel_now.argtypes=[C.c_void_p,C.c_size_t]*3+[C.c_int]
    lib.parcel_now.restype=C.c_int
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
    print("parcel kernel ready",MODULE.name,sha(MODULE))


MODES=("native_ridge","native_lid","native_folds","native_midpoint","native_joint","native_boundary")


def call(raw,cam,mode=1):
    if LIB is None:raise RuntimeError("attach first")
    im=np.frombuffer(raw,"u1")
    coeff=np.array([cam[k] for k in measure.PARAMS],"d")
    out=np.zeros(112,"d")
    if im.shape!=(640*480*7,) or coeff.shape!=(6,) or not np.isfinite(coeff).all() or mode not in range(len(MODES)):
        raise ValueError("invalid parcel input")
    rc=LIB.parcel_now(*(v for a in (im,coeff,out) for v in (a.ctypes.data,a.size)),mode)
    if not 0<=rc<len(ERRORS) or rc in (1,15) or not np.isfinite(out).all():
        raise RuntimeError("parcel native failure")
    if (rc==0)!=(out[71]==2.):raise RuntimeError("incomplete status")
    return rc,out


def analyze(meta,raw,mode=1):
    cam=meta["cam"]
    if mode not in range(len(MODES)):raise ValueError("unknown parcel method")
    v=dict(method="carton",engine=MODES[mode])
    if meta["dim"]:return dict(v,reason="dim")
    if not meta["loc_ok"] or meta["loc_error"]:return dict(v,reason="locator_fault")
    rc,x=call(raw,cam,mode)
    v.update(reason=ERRORS[rc] if rc else "verified_carton")
    if x[71]<1:return v
    pts=x[:24].reshape(8,3)
    a=pts[[0,2,3,1]]
    uv=panels.project(a,cam);right=panels.project(a,cam,1)
    roi=np.r_[np.floor(uv.min(0)),np.ceil(uv.max(0))].astype(int)
    xyz=a.mean(0)
    v.update(proposal="light",face_support=int(x[27]),
        plane=dict(corners=a.tolist(),left=uv.tolist(),right=right.tolist(),xyz=xyz.tolist(),
                   observed=x[24:26].tolist()),
        surface=dict(found=True,roi=roi.tolist(),xyz=xyz.tolist(),uv=panels.project(xyz,cam).tolist(),
                     range_mm=float(np.linalg.norm(xyz))))
    if rc:return v
    if mode>=2:
        v["folds"]=dict(tried=int(x[87]),accepted=int(x[90]),chosen=int(x[88]),height=float(x[89]))
        if mode>=3:
            v["folds"].update(paired=bool(x[91]),height_change=float(x[92]),depth_change=float(x[93]),
                              ridge_gap=float(x[94]),witness_gap=float(x[95]))
    box=measure.geometry(x[[24,26,25]],pts,cam)
    return dict(v,box=box,checks=dict(foot_offset=float(x[29]),
        lid_fit=dict(tiles=int(x[36]),correction=float(x[37]),mad=float(x[38]),
                     rear_support=float(x[34]),mm_per_image_pixel=float(x[33]))),
        depth_proof=dict(trusted=int(x[40]),agree=int(x[41]),cells=int(x[42]),median_px=float(x[43])),
        relief=dict(points=int(x[44]),separated=int(x[45]),wins=int(x[46]),cells=int(x[47])),
        lid=dict(known=int(x[48]),agree=int(x[49]),cells=int(x[50]),rear_cells=int(x[51]),
                 farther=float(x[52]),median_px=float(x[53])))
