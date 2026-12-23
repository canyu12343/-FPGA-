"""Combine complementary projections of the same stationary rigid parcel.

The caller must explicitly confirm one unchanged upright object. Three poses
contain independent camera-relative centres. Only length, width and height
are shared. No images, labels, IDs, current pose or motion model here.
"""
import numpy as np
from scipy.optimize import least_squares
from ..panels import need
from . import replicate


def observations(items,cam):
    check=replicate.compare(items)
    need(check["ok"],check["reason"])
    s=np.array([a.spans for a in items])
    u=np.array([a.facing for a in items])
    r=np.array([a.distance for a in items])
    f,b=float(cam["fx"]),float(cam["baseline_mm"])
    need(np.all(u>=0.) and f>0. and b>0. and np.all(np.isfinite([f,b])),"invalid_profile")
    # At the central ray the image-plane length of an infinitesimal
    # segment is the norm of its projection perpendicular to the ray.
    # Its sensitivity to a small turn grows when the edge recedes in Z.
    transverse=np.sqrt(np.maximum(1.e-12,1.-u*u))
    need(np.min(transverse)>.03,"grazing_edge")
    return s,u,r/f,r/(f*b),transverse


def combine(items,cam,method):
    s,u,mm_px,frac,t=observations(items,cam)
    # Linear propagation, in mm. Independent edge location, common range,
    # and yaw from differential displacement of the wall. These scales
    # are engineering weights and do not define confidence intervals.
    edge=.70*mm_px
    rel=.08*frac
    dist=rel*np.array([a.distance for a in items])
    da=np.arctan2(np.hypot(edge,dist),np.max(s[:,:2],axis=1))
    if method=="projection":
        # Compare only direct transverse resolution and distance.
        wt=1./((edge[:,None]/t)**2+(rel[:,None]*s)**2)
        return (wt*s).sum(0)/wt.sum(0)
    if method=="sensitivity":
        wt=1./((edge[:,None]/t)**2+(rel[:,None]*s)**2+
               (s*da[:,None]*u/t)**2)
        return (wt*s).sum(0)/wt.sum(0)
    need(method in ("horizontal","tangent"),"unknown_projection")
    # Let u be the absolute direction cosines of the camera-to-box ray
    # in object coordinates. The horizontal bearing of each physical edge
    # removes one unknown yaw. The tangent variant retains elevation.
    angle=np.arctan2(u[:,0],u[:,1])
    g=np.hypot(u[:,0],u[:,1])
    need(np.min(g)>.12,"vertical_sight")
    def projected(size,a):
        h=np.column_stack([np.sin(a),np.cos(a)])
        if method=="horizontal":
            p=h[:,::-1]
        else:
            p=np.sqrt(np.maximum(1.e-12,1.-(g[:,None]*h)**2))
        return np.column_stack((p,t[:,2]))*size
    target=projected(s,angle)
    s0=np.median(s,axis=0)
    def loss(x):
        shape=s0*np.exp(x[:3])
        estimates=shape[None]*np.exp(x[6:,None])
        model=projected(estimates,angle+x[3:6])
        return np.r_[((model-target)/edge[:,None]).ravel(),x[3:6]/da,x[6:]/rel]
    answer=least_squares(loss,np.zeros(9),loss="soft_l1",max_nfev=32,
            bounds=(np.r_[np.full(3,-.16),-angle,np.full(3,-.12)],
                    np.r_[np.full(3,.16),np.pi/2.-angle,np.full(3,.12)]))
    out=s0*np.exp(answer.x[:3])
    need(answer.success and np.isfinite(out).all() and out[0]>=out[1],"indeterminate_combination")
    return out
