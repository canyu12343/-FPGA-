"""Constrain table geometry to the observed depth extent of supported patches.

A wall crosses an infinite table plane along one line. If it is beyond all
measured table patches it may still create inliers at the intersection,
and false positives on one side. The limits below are estimated exclusively
from the current calibrated disparity map. No depth band, room length or
object class is passed to the estimator.
"""
import cv2
import numpy as np
from plane_model_v7 import estimate_local_noise,mad
from observed_cuboid_v9 import support


def reliable_extent(disp,valid,desk):
    if disp.ndim!=2 or disp.shape!=desk.shape or valid.shape!=desk.shape:raise ValueError("plane_extent_input")
    band=valid&(desk>.25)&(abs(disp-desk)<np.clip(.007*desk,.10,.35))
    span=max(9,2*(min(disp.shape)//50)+1)
    mass=cv2.boxFilter(band.astype("f"),-1,(span,span),borderType=cv2.BORDER_CONSTANT)
    core=band&(mass>.52)
    if core.sum()<max(300,3*span*span):
        # A sparse depth sensor must not silently define a range cut.
        return None
    qlo,qhi=np.percentile(desk[core],[.6,99.4])
    if qlo<=.25 or qhi<=qlo:raise ValueError("support_depths")
    # Allow unseen area behind the footprint, measured in inverse depth.
    # The front edge is never clipped. A tall object may approach the sensor.
    limit=max(.25,qlo-max(.08*qlo,.15*(qhi-qlo)))
    return float(limit),core


def estimate(rays,disp,valid,weights,fb,prior=None):
    p=support(rays,disp,valid,weights,fb,prior)
    extent=reliable_extent(disp,valid,p["desk"])
    if extent is None:return dict(p,far_disparity=.25,finite=False)
    limit,core=extent
    usable=valid&(disp>=limit)
    if np.any(p["mask"]&~usable) and prior is None:
        # Refit only the observed support, robust to plane intersections at
        # the contact line and outlier depth codes. All coordinates in mm.
        sub=core&usable
        y,x=np.nonzero(sub)
        step=max(1,len(x)//30000)
        idx=y[::step],x[::step]
        pts=rays[idx].astype(float)*(fb/disp[idx])[:,None]
        n,b=p["n"],p["d"]
        for _ in range(4):
            residual=pts@n+b
            tau=max(.35,2.8*mad(residual))
            w=weights[idx]/(1.+(residual/tau)**2)
            if w.sum()<100:break
            c=np.average(pts,axis=0,weights=w)
            z=pts-c
            _,v=np.linalg.eigh((z.T*w)@z)
            u=v[:,0]
            if u@n<0:u=-u
            if n@u<.999:break
            n,b=u,-u@c
        if b<=0:raise ValueError("behind_camera")
        model=-n*(fb/b)
        desk=rays@model
        mask=usable&(desk>.25)&(abs(disp-desk)<np.clip(.007*desk,.10,.35))
        # A revised model cannot collapse the evidence in well supported patches.
        if (mask&core).sum()>.90*core.sum():
            sigma,sd=estimate_local_noise(disp-desk,mask&core,max(12,disp.shape[1]//16))
            p=dict(p,p=model,n=n,d=b,desk=desk,mask=mask,noise=sd,sigma=sigma)
    return dict(p,mask=p["mask"]&usable,far_disparity=limit,finite=True)


def local_valid(plane,disp,valid):
    return valid&(disp>=plane["far_disparity"])

