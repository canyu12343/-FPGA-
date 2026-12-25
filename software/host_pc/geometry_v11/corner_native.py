"""Independent measurement of the visible return, with calibrated endpoints."""
import ctypes as C
from pathlib import Path
import hashlib,os,subprocess,tempfile
import numpy as np
from . import crease_native as cn,measure,support_vote as sv,return_gate as rg
from . import carton_now,visibility,wall_native as wn

SOURCES=(Path(__file__).with_name("corner_kernel.cpp"),*sv.SOURCES)
TAG=hashlib.sha256("".join(map(cn.base.sha,SOURCES)).encode("ascii")).hexdigest()
MODULE=cn.base.LOCAL/("corner_"+TAG[:20]+".dll")
STAMP=MODULE.with_suffix(".sha256")
LIB=None
CLOSURE=("stage","coarse_mm","vertical","offset_mm","normal_mm","samples","scatter","eye_delta",
         "span_mm","foot_px","foot_coverage","h_front","h_side","merit","spread_px","by_lid_mm",
         "tile_height","tile_shift_px","lid_scale","gap_px","coupled_px","width","height","tiles",
         "inliers","rear_cells","contact_mm","scale","coverage","median_px","accepted")
START=148


def attach():
    global LIB
    if LIB is not None:return True
    if os.name!="nt" or C.sizeof(C.c_void_p)!=8 or not MODULE.exists():return False
    if (not STAMP.is_file() or MODULE.resolve()!=MODULE or STAMP.resolve()!=STAMP or
            STAMP.read_text("ascii").strip()!=cn.base.sha(MODULE)):
        raise ValueError("corner kernel digest mismatch")
    lib=C.CDLL(str(MODULE))
    lib.measured_corner.argtypes=[C.c_void_p,C.c_size_t]*3+[C.c_int]
    lib.measured_corner.restype=C.c_int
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
    if not attach():raise RuntimeError("corner solver unavailable")
    print("Orthogonal edges ready",MODULE.name,cn.base.sha(MODULE))


def integrated(raw,cam,broad,*,quick=True):
    if LIB is None:raise RuntimeError("run prepare_station.py")
    buf=np.frombuffer(raw,"u1")
    coeff=np.asarray([cam[k] for k in measure.PARAMS],"d")
    out=np.zeros(START+len(CLOSURE),"d")
    if (buf.shape!=(640*480*7,) or coeff.shape!=(6,) or not np.isfinite(coeff).all()
            or type(broad) is not bool or type(quick) is not bool):raise ValueError("bad exposure")
    rc=LIB.measured_corner(*(v for a in (buf,coeff,out) for v in (a.ctypes.data,a.size)),int(broad)+2*int(quick))
    if (not 0<=rc<len(cn.base.ERRORS) or rc in (1,15) or not np.isfinite(out).all()
            or (not rc)!=(out[71]==2.) or (not rc)!=(out[-1]==1.)):
        raise RuntimeError("inconsistent closure")
    return rc,out


if __name__=="__main__":build()
