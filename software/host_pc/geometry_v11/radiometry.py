"""Checked x64 kernel for the Gaussian polygon and conditional texture model.

The Python implementation in geometry_v10.desk_lines is kept independent.
Each call solves one eye of one exposure, never a stereo correspondence.
"""
from pathlib import Path
import ctypes as C
import hashlib,os,shutil,subprocess,tempfile
import numpy as np

HERE=Path(__file__).resolve()
SOURCES=(HERE.with_name("pixel_cover.cpp"),HERE.with_name("strip_profile.cpp"))
ROOT=HERE.parents[3]
LOCAL=ROOT/".sim_out"/"v11"/"profiles"
COMPILER=Path("D:/computer/mingw64/bin/g++.exe")
VERSION=hashlib.sha256(b"".join(p.read_bytes() for p in SOURCES)).hexdigest()[:20]
MODULE=LOCAL/("radiometry_"+VERSION+".dll")
STAMP=MODULE.with_suffix(".sha256")
LIB=None


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def attach():
    global LIB
    if LIB is not None:return True
    if os.name!="nt" or C.sizeof(C.c_void_p)!=8 or not MODULE.exists():return False
    if (not STAMP.is_file() or MODULE.resolve()!=MODULE or STAMP.resolve()!=STAMP
            or STAMP.read_text("ascii").strip()!=sha(MODULE)):
        raise ValueError("radiometry kernel digest mismatch")
    lib=C.CDLL(str(MODULE))
    for proc in (lib.cover_v11,lib.profile_v11):
        proc.argtypes=[C.c_void_p,C.c_size_t]*4
        proc.restype=C.c_int
    LIB=lib
    return True


def build():
    if os.name!="nt" or C.sizeof(C.c_void_p)!=8:raise RuntimeError("Windows x64 required")
    LOCAL.mkdir(exist_ok=True,parents=True)
    if not MODULE.exists():
        compiler=COMPILER if COMPILER.exists() else shutil.which("g++")
        if not compiler:raise RuntimeError("missing MinGW-w64 compiler")
        with tempfile.TemporaryDirectory(dir=LOCAL) as td:
            out=Path(td)/MODULE.name
            subprocess.run([compiler,"-O3","-std=c++17","-Wall","-Wextra","-Werror","-ffp-contract=off",
                     "-static","-shared","-Wl,--no-insert-timestamp",*SOURCES,"-o",out],check=True,timeout=150)
            tag=sha(out)
            out.rename(MODULE)
            with STAMP.open("x",encoding="ascii") as h:h.write(tag+"\n")
    if not attach():raise RuntimeError("not supported")
    print("radiometry kernel ready",MODULE.name,sha(MODULE))


def call(name,*arrays):
    if LIB is None:raise ValueError("missing_radiometry")
    args=[]
    for a in arrays:
        if a.dtype not in (np.dtype("i4"),np.dtype("f8")) or not a.flags.c_contiguous:
            raise TypeError("buffer type")
        args.extend((a.ctypes.data,a.size))
    code=getattr(LIB,name)(*args)
    if code:
        why={2:"panel_order",3:"indefinite_texture",4:"panel_rank",5:"panel_level_unstable"}
        if name=="cover_v11" and code==2:raise ValueError("collapsed_edge")
        raise ValueError(why.get(code,"invalid_strip_input"))
    if not np.isfinite(arrays[-1]).all():raise ValueError("invalid_derivative")


def cover(points,uv,J,faces,sigma):
    import cv2
    if uv.shape!=(8,2) or J.shape!=(8,2,6) or points.ndim!=2 or points.shape[1]!=5:
        raise ValueError("cover_parameters")
    hull=cv2.convexHull(uv.astype("f"),clockwise=False,returnPoints=False).ravel()
    f=np.asarray(faces,"i")
    if f.shape!=(len(faces),4):raise ValueError("cover_faces")
    ids=np.ascontiguousarray(np.r_[len(faces),len(hull),f.ravel(),hull],"i4")
    cam=np.empty(113)
    cam[:112].reshape(8,14)[:,:2]=uv
    cam[:112].reshape(8,14)[:,2:]=J.reshape(8,12)
    cam[112]=sigma
    out=np.empty((len(points),len(faces)+1,8))
    call("cover_v11",np.ascontiguousarray(points,"d"),cam,ids,out)
    return out


class Strips:
    def __init__(self,o):
        from rigid_kernels_v9 import project_jacobian
        self.jac=project_jacobian
        self.n=len(o["faces"])
        self.m=len(o["ids"])
        self.faces=np.asarray(o["faces"],"i4")
        self.points=np.ascontiguousarray(np.column_stack((o["pts"],o["background"],o["slopes"])),"d")
        self.index=np.ascontiguousarray(np.column_stack((o["group"].ravel(),o["ids"])),"i4")
        self.relative=o["relative"]
        self.std=float(np.sqrt(o["tau"]))
        self.rho=o["rho"].tolist()
        if self.index.shape!=(self.m,10) or o["K"].shape!=(self.n,self.m,9,9):
            raise ValueError("invalid_strip_input")
        if not all(np.array_equal(raw,o["K"][0]) for raw in o["K"][1:]):
            raise ValueError("requires_common_texture")
        self.cfg=np.ascontiguousarray(np.r_[self.n,len(self.points),self.m,int(o["group"].max())+1,
            o["sigma"],o["mean"],o["prior"].ravel(),o["obs"].ravel(),o["K"][0].ravel()],"d")

    def lines(self,v,sc,e):
        uv,J=self.jac(v[:6],*sc,e)
        view=cover(self.points,uv,J,self.faces,v[6])
        data=np.column_stack((view.reshape(len(view),-1),self.relative))
        out=np.empty(106+self.n+2+10*self.m)
        call("profile_v11",data,self.index,self.cfg,out)
        beta=out[106:108+self.n]
        stats=out[108+self.n:].reshape(-1,10)
        return dict(loss=float(out[0]),g=out[1:8],H=out[8:57].reshape(7,7),S=out[57:106].reshape(7,7),
            data=dict(beta=beta.tolist(),sigma=self.std,rho=self.rho,lines=self.m,
                      mad=float(np.median(abs(stats[:,:9]))),power=float(np.median(stats[:,9]))))


if __name__=="__main__":build()
