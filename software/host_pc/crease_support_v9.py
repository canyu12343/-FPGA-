"""Independent diagnostic for rigid boxes with uniform visible panels.

The support and depth checks use the original trusted FPGA samples. Only the
photometric panel geometry is fitted here. No holes or new disparity values
are written. Two binocular observations of the same physical crease are needed.
"""
import numpy as np
import cv2
from scipy.special import ndtr
from visible_faces_v9 import prepare,panels,fit
from plane_model_v7 import mad
from udp_contest_v9 import reliable
from rigid_kernels_v9 import project_jacobian


def classify(im,q,scene,eye):
    a=prepare(im,q,*scene,eye)
    mu=a["mu"][:-1]
    sigma=np.sqrt(a["var"][:-1])
    if len(mu)<2 or not a["pixels"][0] or not any(a["pixels"][1:]):raise ValueError("no_second_panel")
    # Contrast is relative to measured texture. Do not use the object color, size or pose.
    strong=[i for i in range(1,len(mu)) if a["pixels"][i] and
            abs(mu[0]-mu[i])>4.*np.hypot(sigma[0],sigma[i])]
    if not strong:raise ValueError("no_reliable_crease")
    if abs(mu[0]-a["mu"][-1])<4.*sigma[0]:raise ValueError("weak_exterior")
    return a,strong


def check_seams(im,q,scene,eye,sigma,vertical):
    a,strong=classify(im,q,scene,eye)
    v=project_jacobian(q,*scene,eye)[0]+np.r_[0.,eye*vertical]
    top=a["polys"][0]
    result={}
    for k in strong:
        edge=sorted(set(top)&set(a["polys"][k]))
        if len(edge)!=2:continue
        p,r=v[edge]
        span=float(np.linalg.norm(r-p))
        cut=3*sigma
        if span<max(10.,2*cut+6.):continue
        t=(r-p)/span
        n=np.r_[-t[1],t[0]]
        if n@(v[top].mean(axis=0)-p)<0:n=-n
        lo=np.maximum(0,np.floor(np.minimum(p,r)-4*sigma).astype(int))
        hi=np.minimum(im.shape[::-1],np.ceil(np.maximum(p,r)+4*sigma).astype(int)+1)
        yy,xx=np.mgrid[lo[1]:hi[1],lo[0]:hi[0]]
        u=(xx-p[0])*t[0]+(yy-p[1])*t[1]
        s=(xx-p[0])*n[0]+(yy-p[1])*n[1]
        keep=(u>cut)&(u<span-cut)&(np.abs(s)<2.5*sigma)
        if keep.sum()<16:continue
        amps=a["mu"][0]-a["mu"][k]
        I=(im[yy[keep],xx[keep]].astype(float)-a["mu"][k])/amps
        delta=s[keep]
        tangent=u[keep]
        votes=[]
        for portion in (tangent<span/2,tangent>=span/2):
            if portion.sum()<6:continue
            offset=0.
            for _ in range(5):
                z=(delta[portion]-offset)/sigma
                e=ndtr(z)-I[portion]
                g=np.exp(-.5*z*z)/(sigma*np.sqrt(2*np.pi))
                weight=1./(1.+(e/.20)**2)
                offset+=np.clip(np.sum(e*g*weight)/max(1.e-9,np.sum(g*g*weight)),-.5,.5)
            if abs(offset)<.5 and np.median(abs(e))<.20:votes.append(float(offset))
        if len(votes)==2:result["-".join(map(str,edge))]=votes
    return result


def roof_evidence(q6,conf,q,scene,noise):
    """Compare observed roof returns with the fitted face and a flat desk null.

    Counts by quadrant avoid treating hundreds of overlapping 11x11
    measurements at one corner as spatially distributed support.
    """
    n,b,basis,cam=scene
    fx,fy,cx,cy,B,dcx=cam
    top=project_jacobian(q,*scene,0)[0][1::2]
    lo=np.maximum(0,np.floor(top.min(0)).astype(int)-3)
    hi=np.minimum(q6.shape[::-1],np.ceil(top.max(0)).astype(int)+4)
    if np.any(hi-lo<7):raise ValueError("small_roof")
    mask=np.zeros((hi[1]-lo[1],hi[0]-lo[0]),"u1")
    hull=cv2.convexHull(np.rint((top-lo)*16).astype("i"))
    cv2.fillConvexPoly(mask,hull,1,shift=4)
    dist=cv2.distanceTransform(mask,cv2.DIST_L2,5)
    interior=dist>min(5.5,.4*dist.max())
    sl=np.s_[lo[1]:hi[1],lo[0]:hi[0]]
    keep=reliable(q6[sl],conf[sl])&interior
    y,x=np.nonzero(keep)
    if len(x)<40:raise ValueError("no_raw_roof")
    x=x+lo[0]
    y=y+lo[1]
    d=q6[y,x].astype(float)/64.-dcx
    p=-n*fx*B/b
    floor=(x-cx)*(p[0]/fx)+(y-cy)*(p[1]/fy)+p[2]
    roof=floor*b/(b-q[5])
    below=abs(d-floor)
    above=abs(d-roof)
    good=(above<3.*noise)&(below>3.*noise)
    if np.median(roof-floor)<6.*noise:raise ValueError("unseparated_roof")
    mid=top.mean(axis=0)
    sector=2*(x>=mid[0]).astype(int)+(y>=mid[1]).astype(int)
    votes=0
    for i in range(4):
        k=sector==i
        if k.sum()>=6 and np.count_nonzero(good&k)>=3 and np.median(below[k]-above[k])>0:votes+=1
    if votes<3 or good.sum()<20:raise ValueError("insufficient_roof_consensus")
    return dict(measured=int(len(x)),verified=int(good.sum()),sectors=votes,
                raw_coverage=float(np.mean(keep[interior])),margin_px=float(np.median(below-above)))


def candidate(images,q6,conf,q,scene,noise,vertical):
    n,b,basis,c=scene
    if not (abs(vertical)<.5 and np.isfinite(noise) and noise>0):raise ValueError("unreliable_desk")
    for eye,im in enumerate(images):classify(im,q,scene,eye)
    m,diag=fit(images,q,n,b,basis,c,q6,6,conf,noise)
    if not .46<diag["sigma"]<1.6:raise ValueError("blur_bound")
    if min(diag["gains"][:2])<=0:raise ValueError("one_eye_only")
    pair=[check_seams(im,m,scene,eye,diag["sigma"],vertical) for eye,im in enumerate(images)]
    shared=sorted(set(pair[0])&set(pair[1]))
    if not shared:raise ValueError("no_shared_crease")
    support=roof_evidence(q6,conf,m,scene,noise)
    return m,dict(creases=pair,shared=shared,roof=support,fit=diag)
