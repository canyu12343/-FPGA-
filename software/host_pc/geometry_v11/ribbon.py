"""Diagnostic: two independent cues for the thickness of a grazing cap.

A front plane is measured in FPGA disparity. The two outline bends are
a geometric cue. Independently, compare a single blurred material step
with a second optical interface on the *interior* of each eye. No colour
model, texture identities, array of preset sizes, or object distance is used.
A rejected cue remains a diagnostic only. No missing depth codes are filled.
"""
import numpy as np
from scipy.special import ndtr
from scipy.optimize import least_squares
from . import measure as m, panels as p, hull, visible, anchored, fixed_session as fs


def ray_band(face,k,cam,eye,img):
    a,u,v,L,H,F,D,A=hull.geometry(face,k,cam)
    s=face["scale"]
    # Avoid the corners used for the independent shape test. Do not
    # sample down the proposed side width or use the estimated crease.
    x=np.linspace(.28*L,.72*L,81)
    d=np.arange(-8.,min(60.,.45*H/s),.5)
    p.need(len(d)>=36,"short_scan")
    points=a+u*x[:,None,None]+v*s*d[None,:,None]
    grid=p.project(points,cam,eye)
    im,ok=p.at(img,grid)
    p.need(ok.all(),"scan_outside")
    return d,im,float(F[eye]),float(D[eye]/s)


def steps(x,y):
    """Two piecewise-constant interfaces, blur and local linear gradients."""
    avg=float(np.median(y))
    slope=np.gradient(y,.5)
    outer=np.abs(slope)*(abs(x)<3.)
    o=float(x[outer.argmax()])
    p.need(max(outer)>=3.,"weak_outer")
    # Fit nuisance slopes on the background and front, independent of
    # the intermediate reflectance. Bound intensities and optical blur.
    def model(a):
        b,g,f,t,x0,s=a[:6]
        left=b+g*(x-x0)
        rect=ndtr((x-x0)/s)
        if len(a)==6:return left*(1.-rect)+(f+t*(x-x0))*rect
        level,seam=a[6:]
        front=ndtr((x-seam)/s)
        return left*(1.-rect)+level*(rect-front)+front*(f+t*(x-seam))
    def fit(a):
        lo=[0.,-6.,0.,-6.,-4.,.38]
        hi=[255.,6.,255.,6.,4.,2.5]
        if len(a)>6:
            lo.extend([0.,o+1.])
            hi.extend([255.,x[-1]-3.])
        start=np.clip(a,lo,hi)
        return least_squares(lambda v:model(v)-y,start,bounds=(lo,hi),loss="soft_l1",
                             f_scale=2.,x_scale="jac",max_nfev=55)
    # Coarse change point search. No priors from the outline fit.
    pars=[np.median(y[:6]),0.,avg,0.,o,1.]
    base=fit(pars)
    h=np.arange(o+1.5,x[-1]-3.,.75)
    p.need(len(h)>0,"insufficient_band")
    t=ndtr((x-h[:,None]))
    mask=ndtr(x-o)
    J=np.stack([np.broadcast_to(1.-mask,t.shape),mask-t,t,(x-h[:,None])*t],2)
    M=J.transpose(0,2,1)
    bet=np.linalg.solve(M@J+np.eye(4)*.01,(M@y)[...,None])
    e=(J@bet)[...,0]-y
    loss=np.hypot(e,2.).sum(1)
    j=int(np.argmin(loss))
    b,cap,f,grad=bet[j,:,0]
    v=fit([b,0.,f,grad,o,1.,cap,h[j]])
    b,g,f,t,x0,s,cap,seam=v.x
    sep=seam-x0
    noise=max(1.,1.4826*np.median(abs(v.fun)))
    # Half-pixel interpolation does not double the number of observations.
    n=len(y)/2.
    improvement=n*np.log((base.cost+n)/(v.cost+n))-2.*np.log(n)
    return dict(outer=float(x0),seam=float(seam),gap=float(sep),sigma=float(s),
                contrast=float(f-cap),noise=float(noise),model_gain=float(improvement),
                solved=bool(base.success and v.success),outer_contrast=float(cap-b))


def profile(d,im,F,D):
    v=steps(d,np.median(im,axis=0))
    lo,hi=v["outer"],v["seam"]
    band=(d>=lo)&(d<=hi+1.)
    p.need(D+lo>1. and band.any(),"invisible_return")
    def size(x,h):return F*(h-x)/(D+x)
    t=size(lo,hi)
    # Independent half-sample perturbation at either line.
    v.update(thickness_mm=float(t),
             sample_band_mm=[size(lo+.5,hi-.5),size(lo-.5,hi+.5)],
             clipped=float(np.mean((im[:,band]>=254)|(im[:,band]<=1))))
    issues=[]
    if not v["solved"]:issues.append("nonstationary_fit")
    if v["clipped"]>.05:issues.append("clipped_crease")
    if v["model_gain"]<10.:issues.append("one_step_suffices")
    if v["gap"]<3.*v["sigma"]:issues.append("merged_steps")
    if min(abs(v["contrast"]),abs(v["outer_contrast"]))<4.*v["noise"]:issues.append("weak_crease")
    if not issues:
        # Reject one printed stroke or a seam present in only part of the image.
        tiles=[steps(d,np.median(a,axis=0)) for a in np.split(im,3)]
        errors=[abs(a["seam"]-hi) for a in tiles]
        v["sector_deviation_px"]=max(errors)
        if max(errors)>1. or any(a["contrast"]*v["contrast"]<=0. or
              not a["solved"] or a["model_gain"]<=0. for a in tiles):issues.append("broken_crease")
    return dict(v,issues=issues)


def closure(face,k,cam,shape,h,t):
    a,u,v,L,H,*_=hull.geometry(face,k,cam)
    p.need(v[1]>.76,"not_top")
    h0=H-h*face["scale"]
    p.need(0<h0<H and t>0.,"ambiguous_cap")
    axes=np.stack([-v*h0,u*L,face["n"]*t])
    code=np.column_stack([(np.arange(8)&b)>0 for b in (1,2,4)])
    return m.geometry([L,t,h0],a+v*H+code@axes,cam,sensor=shape[::-1])


def accept(geom,profiles):
    # Only two independent, agreeing eyes plus an observable pair of bends.
    reasons=list(geom["issues"])
    for v in profiles:reasons.extend(v["issues"])
    a,b=profiles
    if a["contrast"]*b["contrast"]<=0.:reasons.append("eye_polarity")
    if abs(a["seam"]-b["seam"])>1.:reasons.append("seam_parallax")
    lo,hi=geom["band_mm"]
    for v in profiles:
        if not lo<=v["thickness_mm"]<=hi:reasons.append("independent_disagreement")
        if abs(geom["both"]["h_px"]-v["seam"])>1.:reasons.append("different_seam")
    return sorted(set(reasons))


def solve(face,cam,data):
    visible.accept(face,cam,*data[2:])
    out=dict(status="insufficient_geometry",published=False,physical_accuracy_verified=False,
             surface_mm=face["dims"].tolist(),surface=face["xyz"].tolist(),tests=[])
    for geom in hull.solve(face,cam,data[:2]):
        k=geom["edge"]
        if hull.side(face,k)[2][1]<=.76:continue
        r=dict(outline=geom)
        out["tests"].append(r)
        try:
            profiles=[]
            for e in range(2):
                profiles.append(profile(*ray_band(face,k,cam,e,data[e])))
            issues=accept(geom,profiles)
            r.update(profiles=profiles,issues=issues)
            if not issues:
                box=closure(face,k,cam,data[0].shape,geom["both"]["h_px"],geom["thickness_mm"])
                r.update(depth_proof=fs.depth_proof(box,data,cam),diagnostic_cuboid=box)
                out["status"]="consistent_cues"
        except m.NUMERIC as e:r["error"]=str(e)[:80]
    if out["status"]!="consistent_cues" and out["tests"]:out["status"]="ambiguous_return"
    return out


def detect(data,cam,proposal):
    routes=[]
    try:
        if proposal:
            rect=anchored.seed(data,cam,proposal)
            face=p.candidate(rect,data,cam)
            p.need(visible.correspondence(face["roi"],proposal)>=.5,"roi_drift")
            return dict(solve(face,cam,data),method="guided")
    except m.NUMERIC as e:routes.append(str(e)[:80])
    try:
        candidates,_,_=p.patches(data,cam,cap=1)
        p.need(bool(candidates),"no_plane")
        face=p.candidate(candidates[0],data,cam)
        return dict(solve(face,cam,data),method="unguided",initial=routes)
    except m.NUMERIC as e:
        return dict(status="no_surface",reason=str(e)[:80],tests=[],initial=routes,published=False)
