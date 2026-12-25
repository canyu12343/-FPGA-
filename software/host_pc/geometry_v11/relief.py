"""Test solid-vs-table disparity on the SAME exposure, independently of brightness.

A box with a convincing silhouette may be a printed sheet. Absolute agreement
with its depth to one pixel is insufficient if the null model fits as well.
Tile votes reduce the weight of repeated texture within a single SGM window.
"""
import numpy as np
import cv2
from udp_contest_v9 import reliable
from .panels import need


def evidence(box,data,table,noise):
    q,c=data[2:]
    n,b,_,(fx,fy,cx,cy,B,dc)=table
    fb=fx*B
    need(np.isfinite(noise) and noise>=0. and b>0.,"invalid_support")
    pts=np.asarray(box["corners"],float)
    axes=pts[[1,2,4]]-pts[0]
    lengths=np.linalg.norm(axes,axis=1)
    need(np.isfinite(pts).all() and lengths.min()>0,"bad_solid")
    unit=axes/lengths[:,None]
    center=pts.mean(0)@unit.T
    uv=np.asarray(box["left"],float)
    lo=np.floor(uv.min(0)).astype(int)
    hi=np.ceil(uv.max(0)).astype(int)
    need(np.all(lo>=0) and np.all(hi<=q.shape[::-1]) and np.min(hi-lo)>=7,"clipped_stereo")
    mask=np.zeros((hi[1]-lo[1],hi[0]-lo[0]),"u1")
    cv2.fillConvexPoly(mask,cv2.convexHull(np.rint(uv-lo).astype("i")),1)
    mask=cv2.erode(mask,np.ones((7,7),"u1"),borderValue=0)
    # Work only at original sensor coordinates. No hole filling and no interpolation.
    y,x=np.nonzero(mask)
    x+=lo[0]; y+=lo[1]
    known=reliable(q[y,x],c[y,x])
    x,y=x[known],y[known]
    need(x.size>=24,"insufficient_relief")
    rays=np.column_stack(((x-cx)/fx,(y-cy)/fy,np.ones(x.size)))
    v=rays@unit.T
    v=np.where(abs(v)>1.e-10,v,np.copysign(1.e-10,v))
    near=(center-.5*lengths)/v
    far=(center+.5*lengths)/v
    front=np.minimum(near,far)
    z=front.max(1)
    d0=-(fb/b)*(rays@n)
    keep=(z>0)&(z<np.maximum(near,far).min(1))&(d0>0.)
    d0=d0[keep]
    d1=fb/z[keep]
    obs=q[y[keep],x[keep]]/64.-dc
    expected=d1-d0
    actual=obs-d0
    # Half of the model gap is the equal-likelihood boundary. Use a noise
    # guard against an apparent relief of only a few disparity codes.
    sigma=max(2./64.,float(noise))
    informative=expected>=2.*sigma
    bins=3*((y[keep]-lo[1])*3//(hi[1]-lo[1]))+(x[keep]-lo[0])*3//(hi[0]-lo[0])
    ok=informative&(actual>=2.*sigma)&(actual>expected*.5)&(np.abs(obs-d1)<1.)
    count=np.bincount(bins[informative],minlength=9)
    goods=np.bincount(bins[ok],minlength=9)
    votes=(count>=3)&(goods*2>count)
    return dict(points=int(len(d0)),separated=int(informative.sum()),wins=int(ok.sum()),
                cells=int(votes.sum()),rows=int(votes.reshape(3,3).any(1).sum()),
                cols=int(votes.reshape(3,3).any(0).sum()),sigma_px=sigma,
                observed_px=float(np.median(actual[informative])) if informative.any() else None,
                predicted_px=float(np.median(expected[informative])) if informative.any() else None)


def certify(box,data,table,noise):
    v=evidence(box,data,table,noise)
    need(v["separated"]>=max(24,.25*v["points"]) and v["wins"]>.5*v["separated"] and
         v["cells"]>=4 and min(v["rows"],v["cols"])>=2,"flat_or_unverified")
    return v
