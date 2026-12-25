"""Compete a candidate rigid solid against its calibrated support plane.

Read-only terminal check. The two projections, fitted dimensions and timestamp
are fixed before this test. Only trusted FPGA disparities score either model.
"""
import numpy as np
import cv2
from udp_contest_v9 import reliable
from .panels import need


def samples(box,data,table):
    q,c=data[2:]
    n,b,_,(fx,fy,cx,cy,B,dc)=table
    fb=fx*B
    pts=np.asarray(box["corners"],float)
    need(pts.shape==(8,3) and np.isfinite(pts).all() and b>0.,"bad_solid")
    axes=pts[[1,2,4]]-pts[0]
    lengths=np.linalg.norm(axes,axis=1)
    need(min(lengths)>0.,"bad_solid")
    u=axes/lengths[:,None]
    center=pts.mean(0)@u.T
    uv=np.asarray(box["left"],float)
    lo,hi=np.floor(uv.min(0)).astype(int),np.ceil(uv.max(0)).astype(int)
    dim=hi-lo
    need(min(lo)>=0 and np.all(hi<=q.shape[::-1]) and min(dim)>=7,"clipped_stereo")
    mask=np.zeros(tuple(dim[::-1]),"u1")
    cv2.fillConvexPoly(mask,cv2.convexHull(np.rint(uv-lo).astype("i")),1)
    mask=cv2.erode(mask,np.ones((7,7),"u1"),borderValue=0)
    y,x=np.nonzero(mask)
    x+=lo[0];y+=lo[1]
    ok=reliable(q[y,x],c[y,x])
    need(int(ok.sum())>=24,"insufficient_relief")
    x,y=x[ok],y[ok]
    rays=np.column_stack(((x-cx)/fx,(y-cy)/fy,np.ones(x.size)))
    local=rays@u.T
    v=np.where(abs(local)>1.e-10,local,np.copysign(1.e-10,local))
    near,far=(center-.5*lengths)/v,(center+.5*lengths)/v
    z=np.minimum(near,far).max(1)
    d0=-(fb/b)*(rays@n)
    keep=(z>0)&(z<np.maximum(near,far).min(1))&(d0>0.)
    x,y=x[keep],y[keep]
    return x,y,q[y,x]/64.-dc-d0[keep],fb/z[keep]-d0[keep],lo,hi


def local_bias(data,table,lo,hi,noise):
    """Limited common shift from the table outside the whole projection."""
    q,c=data[2:]
    n,b,_,(fx,fy,cx,cy,B,dc)=table
    y,x=np.mgrid[max(0,lo[1]-33):min(q.shape[0],hi[1]+33):3,
                 max(0,lo[0]-33):min(q.shape[1],hi[0]+33):3]
    ring=(x<lo[0]-7)|(y<lo[1]-7)|(x>=hi[0]+7)|(y>=hi[1]+7)
    expected=-(fx*B/b)*(n[0]*(x-cx)/fx+n[1]*(y-cy)/fy+n[2])
    observed=q[y,x]/64.-dc-expected
    ok=ring&(expected>0)&reliable(q[y,x],c[y,x])
    good=ok&(abs(observed)<3*noise)
    if good.sum()<max(24,.5*ok.sum()):return 0.
    delta=float(np.median(observed[good]))
    return delta if abs(delta)<=noise else 0.


def evidence(box,data,table,noise,*,local=True):
    x,y,actual,expected,lo,hi=samples(box,data,table)
    need(np.isfinite(noise) and noise>=0.,"invalid_support")
    scale=max(float(noise),2./64.)
    bias=local_bias(data,table,lo,hi,scale) if local else 0.
    use=expected>=scale
    need(int(use.sum())>=max(24,.25*len(x)),"insufficient_relief")
    a=actual[use]-bias
    e=a-expected[use]
    # Bounded symmetric loss contrast. A disparity far from both
    # predictions is nearly neutral, even when one error is slightly lower.
    contrast=(a*a-e*e)/(2.*scale*scale+a*a+e*e)
    # A non-overlapping tile is the unit of support, not each repeated
    # disparity in the same 11x11 matching window.
    ix=(x[use]-lo[0])//11
    iy=(y[use]-lo[1])//11
    width=int((hi[0]-lo[0]+10)//11)
    labels=iy*width+ix
    count=np.bincount(labels)
    occupied=count>=3
    size=int(occupied.sum())
    need(size>=4,"insufficient_relief")
    avg=np.bincount(labels,weights=contrast)[occupied]/count[occupied]
    depth=np.bincount(labels,weights=abs(e)<1.)[occupied]/count[occupied]
    win=(avg>0.)&(depth>.5)
    k=np.flatnonzero(occupied)[win]
    score=float(np.mean(avg))
    spread=float(np.std(avg,ddof=1)/np.sqrt(size))
    return dict(tiles=size,positive=int(win.sum()),rows=int(len(np.unique(k//width))),
                cols=int(len(np.unique(k%width))),score=score,spread=spread,bias_px=bias,
                sigma_px=scale,points=int(len(x)),usable=int(len(a)),
                observed_px=float(np.median(a)),expected_px=float(np.median(expected[use])))


def accept(v):
    # A deterministic heterogeneity penalty, not a statistical guarantee
    # of independence between tiles in a semi-global stereo matcher.
    return (v["positive"]*2>v["tiles"] and v["positive"]>=4 and min(v["rows"],v["cols"])>=2
            and v["score"]>2*v["spread"] and v["observed_px"]>v["sigma_px"])


def certify(box,data,table,noise):
    v=evidence(box,data,table,noise)
    need(accept(v),"flat_or_unverified")
    return v
