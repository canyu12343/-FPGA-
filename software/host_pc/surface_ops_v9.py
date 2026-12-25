"""Portable reference and Win64 single-threaded surface kernels for OSC9."""
import argparse
import ctypes as ct
from functools import lru_cache
import hashlib
import os
from pathlib import Path
import subprocess
import tempfile
from workstation_depth_v9 import np,cv2
from plane_delta_v9 import register as reference_phase
from surface_null_v9 import motion as reference_motion

ROOT=Path(__file__).resolve().parents[2]
SOURCE=Path(__file__).with_name("osc9_surface.cpp")
BIN=ROOT/".sim_out/v9/receiver"
PIN="49b0234cdfcec1965d3b922fe16bf8e7a435fbb057b4de33de0225b4c29058ea"
DLL=BIN/("surface_"+PIN[:16]+".dll")
TAG=DLL.with_suffix(".sha256")
COMPILER=Path("D:/computer/mingw64/bin/g++.exe")


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def check():
    if sha(SOURCE)!=PIN:raise ValueError("different surface source")
    if not DLL.is_file() or not TAG.is_file() or sha(DLL)!=TAG.read_text(encoding="ascii").strip():
        raise ValueError("surface binary mismatch")


def build():
    if os.name!="nt" or ct.sizeof(ct.c_void_p)!=8:raise RuntimeError("Win64 target")
    if sha(SOURCE)!=PIN:raise ValueError("different surface source")
    BIN.mkdir(parents=True,exist_ok=True)
    if not DLL.exists():
        with tempfile.TemporaryDirectory(dir=BIN) as d:
            target=Path(d)/DLL.name
            subprocess.run([str(COMPILER),"-std=c++17","-O3","-ffp-contract=off","-static","-shared","-Wall",
                            "-Wextra","-Werror","-Wl,--no-insert-timestamp",str(SOURCE),"-o",str(target)],check=True)
            digest=sha(target)
            if sha(SOURCE)!=PIN:raise ValueError("changed while compiling")
            with TAG.open("x",encoding="ascii") as fh:fh.write(digest+"\n")
            target.rename(DLL)
    check()
    print(DLL,sha(DLL))


@lru_cache(None)
def native():
    if not DLL.exists() and not TAG.exists():return None
    check()
    lib=ct.CDLL(str(DLL))
    ptr=ct.c_void_p; num=ct.c_int; real=ct.c_double
    lib.osc_motion.argtypes=[ptr]*5+[num,num,real,ptr]
    lib.osc_phase.argtypes=[ptr,ptr,num,num,ptr,ptr,num,real,real,ptr]
    lib.osc_rank.argtypes=[ptr]*5+[num,num]
    for fn in (lib.osc_rank,lib.osc_motion,lib.osc_phase):fn.restype=num
    return lib


def rank(rays,d,planes,wt,tol):
    n,m=len(rays),len(planes)
    if (rays.shape!=(n,3) or planes.shape!=(m,3) or
            not all(a.shape==(n,) for a in (d,wt,tol))):raise ValueError("bad shape")
    arrays=[np.ascontiguousarray(a,dtype=t) for a,t in zip((rays,d,planes,wt,tol),("f","f","f","d","d"))]
    if native() is None:
        A,v,P,w,r=arrays
        scores=np.maximum(0.,1.-((A@P.T-v[:,None])/r[:,None])**2)
        return int(np.argmax(w@scores))
    k=native().osc_rank(*(x.ctypes.data for x in arrays),n,m)
    if not 0<=k<m:raise ValueError("rank_failed")
    return k


def motion(A,B,mask,sigma=1.):
    if A.ndim!=2 or A.shape!=B.shape or A.shape!=mask.shape:raise ValueError("bad motion crop")
    if native() is None:return reference_motion(A,B,mask,sigma)
    mean=(A+B)*.5
    dx=cv2.Sobel(mean,cv2.CV_32F,1,0,ksize=3,scale=.125)
    dy=cv2.Sobel(mean,cv2.CV_32F,0,1,ksize=3,scale=.125)
    args=[np.ascontiguousarray(a,"f") for a in (A,B,dx,dy)]+[np.ascontiguousarray(mask,"u1")]
    out=np.zeros(8,dtype="d")
    code=native().osc_motion(*(a.ctypes.data for a in args),*A.shape,float(sigma),out.ctypes.data)
    if code or not np.all(np.isfinite(out)):raise ValueError("optical_support")
    ans=dict(zip(("dx","dy","error","spread","contrast","blocks","n","gain"),out.tolist()))
    ans["n"]=int(ans["n"])
    return ans


def phase(pair,cam,p,y,x):
    if x.ndim!=1 or x.shape!=y.shape or x.dtype.kind not in "iu" or y.dtype.kind not in "iu":
        raise ValueError("bad phase samples")
    if native() is None:return reference_phase(pair,cam,p,y,x)
    if len(pair)!=2 or pair[0].ndim!=2 or pair[0].shape!=pair[1].shape:
        raise ValueError("bad phase raster")
    left,right=(np.ascontiguousarray(a,"u1") for a in pair)
    fx,fy,cx,cy,B,dc=cam
    h,w=left.shape
    use=(y>4)&(y<h-5)&(x>7)&(x<w-8)
    x=x[use];y=y[use]
    disparity=(x-cx)*(p[0]/fx)+(y-cy)*(p[1]/fy)+p[2]+dc
    k=np.rint(disparity).astype("i")
    ids=np.flatnonzero((x-k>=7)&(x-k<w-7)&(k>0))
    if len(ids)<50:raise ValueError("no_optical_baseline")
    if len(ids)>640:ids=ids[np.linspace(0,len(ids)-1,640,dtype=int)]
    xyk=np.ascontiguousarray(np.column_stack((x[ids],y[ids],k[ids])),"<i4")
    base=np.ascontiguousarray(disparity[ids]-k[ids],"d")
    out=np.empty(7,dtype="d")
    code=native().osc_phase(left.ctypes.data,right.ctypes.data,h,w,xyk.ctypes.data,base.ctypes.data,
                            len(ids),p[0]/fx,p[1]/fy,out.ctypes.data)
    if code or not np.isfinite(out).all():raise ValueError("unresolved_phase")
    r=dict(zip(("dx","vertical","sigma","effective","rho","n","noise"),out.tolist()))
    r["n"]=int(r["n"])
    return r


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--build",action="store_true")
    if parser.parse_args().build:build()
    print("surface kernel",sha(DLL) if native() is not None else "reference")

