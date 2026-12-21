"""Consistency check for two different explanations of an apparent top stripe.

A forward projection only. The surface comes from FPGA Q6. This module
has no camera, scanner, weight file or access to a box identity. It never
returns a cuboid or fills unavailable depth.
"""
import numpy as np
from scipy.special import ndtr
from scipy.optimize import minimize_scalar
from . import hull, ribbon, panels as p, anchored, visible, measure as m


def aperture(face,k,cam,eye,img):
    """Sample near both projected ends. Distances in front-plane pixels."""
    a,u,v,L,H,F,D,A=hull.geometry(face,k,cam)
    s=face["scale"]
    F,D,A,L,H=F[eye]/s,D[eye]/s,A[eye]/s,L/s,H/s
    d,phot,*_=ribbon.ray_band(face,k,cam,eye,img)
    mid=np.median(phot,axis=0)
    # profile takes a metric focal-plane distance and an image offset.
    # F is normalised above for the silhouette model. Restore its mm unit.
    values=ribbon.profile(d,phot,F*s,D)
    p.need(values["solved"] and values["gap"]>0 and values["gap"]<.4*H,"bad_central_radiometry")
    start,end=values["outer"],values["seam"]
    sig=values["sigma"]
    bg=np.median(mid[d<start-3*sig]) if d.min()<start-3*sig else mid[0]
    # Derive a central cap and background from the two transitions. The
    # absolute background is re-estimated at each slice, away from the bend.
    cap=bg+values["outer_contrast"]
    front=cap+values["contrast"]
    p.need(abs(cap-bg)>=10,"weak_central_edge")
    xs=np.arange(.5,min(.275*L,60.),1.)
    p.need(len(xs)>=10,"tiny_cap")
    x=np.r_[xs,L-xs]
    y=np.arange(start-7.,end+5.,1.)
    grid=a+s*(u*x[:,None,None]+v*y[None,:,None])
    sample,ok=p.at(img,p.project(grid,cam,eye))
    p.need(ok.all(),"incomplete_endpoints")
    foreground=np.median(sample[:,y>=end+2.],axis=1)
    baseline=np.median(sample[:,:4],axis=1)
    # The connecting edge terminates inside a corner with blurred vertical
    # and horizontal extents. Include its optical footprint on both sides.
    gh,wt=np.polynomial.hermite.hermgauss(9)
    gx=x[:,None]+gh[None,:]*(np.sqrt(2)*sig)
    weight=((gx>=0)&(gx<=L))*(wt[None,:]/np.sqrt(np.pi))
    wet=np.maximum(0.,np.minimum(gx/A,(L-gx)/(L-A)))
    # A column with a different foreground patch or a background nearly as
    # bright as the cap is less informative. No texture class is assumed.
    quality=np.minimum((baseline-cap)**2/((bg-cap)**2),1.)
    quality*=np.minimum(1.,np.abs(front-bg)/(np.abs(foreground-front)+1.))
    quality*=np.sum(weight,axis=1)**2
    p.need(quality.sum()>8.,"unusable_corners")

    def predict(t,link,split=False):
        # Intersect the two depth-directed segments with the line of the
        # back rim. The same t also predicts the front fold in both eyes.
        t=float(t)/s
        rise=(D+start)*t/F
        seam=start+rise if link else end
        edge=start+rise-np.minimum(t/(F+t),wet)*(D+start+rise)
        area=np.einsum("ijk,ij->ik",ndtr((y[None,None,:]-edge[:,:,None])/sig),weight)
        fill=np.sum(weight,1)[:,None]*ndtr((y[None,:]-seam)/sig)
        fill=np.minimum(fill,area)
        est=baseline[:,None]*(1-area)+cap*(area-fill)+front*fill
        noise=max(2.,values["noise"])
        loss=np.hypot(est-sample,noise)-noise
        column=loss.mean(1)
        if split:return [float(np.average(u,weights=w)) if w.sum()>1. else None for
                   u,w in zip(np.split(column,2),np.split(quality,2))]
        return float(np.average(column,weights=quality))

    def best(link):
        # Search by projected contraction for numerical conditioning.
        upper=min(2*F,3*max(L,H))*s
        g=np.linspace(0.,upper/(F*s+upper),33)
        widths=F*s*g/(1.-g)
        loss=[predict(t,link) for t in widths]
        j=int(np.argmin(loss))
        o=minimize_scalar(lambda t:predict(t,link),method="bounded",
               bounds=(widths[max(0,j-1)],widths[min(j+1,len(g)-1)]),options={"xatol":.01})
        p.need(o.success,"minimization_failed")
        t=float(o.x)
        return dict(t=t,gap=float((D+start)*t/(s*F)),loss=float(o.fun),side=predict(t,link,True),
            predicted_width=(t/(F*s+t)*np.r_[A,L-A]).tolist(),
            no_side=float(loss[0]),at_phot=predict(values["thickness_mm"],link))

    return dict(profile=values,view_angle=float(np.degrees(np.arctan2(D+start,F))),
        free=best(False),linked=best(True),camera_x_frac=float(A/L),
        side_count=len(xs),contrast=float(cap-bg))


def estimate(data,cam,proposal):
    # Do not use the optional geometric fit to initialise the radiance fit.
    face=p.candidate(anchored.seed(data,cam,proposal),data,cam)
    p.need(visible.correspondence(face["roi"],proposal)>=.5,"changed_target")
    visible.accept(face,cam,*data[2:])
    possibilities=[]
    for k in range(4):
        if hull.side(face,k)[2][1]<.76:continue
        try:
            eyes=[aperture(face,k,cam,i,data[i]) for i in range(2)]
            possibilities.append(dict(edge=k,eyes=eyes))
        except m.NUMERIC as e:possibilities.append(dict(edge=k,reason=str(e)[:80]))
    return dict(angles=possibilities,original=hull.solve(face,cam,data[:2]),
                normal=face["n"].tolist(),physical_accuracy_verified=False)
