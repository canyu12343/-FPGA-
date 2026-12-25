"""Can an upright wall, separate from the desk, be seen in this exposure?

The contour fit is final before this test. A flat silhouette can collapse an
outline estimate to a thin slab. Do not infer a wall narrower than the Census
support. Use only front-facing vertical patches with measured FPGA disparity.
"""
import cv2
import numpy as np
from . import relief,bench_witness
from .panels import need
from udp_contest_v9 import reliable


def side(box,data,table,noise):
    q,c=data[2:]
    n,b,_,(fx,fy,cx,cy,B,dc)=table
    pts=np.asarray(box["corners"],float)
    uv=np.asarray(box["left"],float)
    rt=np.asarray(box["right"],float)
    need(pts.shape==(8,3) and np.isfinite(pts).all() and np.isfinite(noise) and noise>=0 and b>0 and
         uv.shape==rt.shape==(8,2) and np.isfinite(uv).all() and np.isfinite(rt).all() and
         np.all(pts[:,2]>0) and np.shape(n)==(3,) and abs(np.linalg.norm(n)-1.)<1.e-3,"bad_solid")
    for im in (uv,rt):
        need(np.all(im>=0.) and np.all(im<q.shape[::-1]),"clipped_stereo")
    up=pts[1]-pts[0]
    need(np.linalg.norm(up)>0 and abs(up@n)>.99*np.linalg.norm(up),"not_vertical")
    center=pts.mean(0)
    scale=max(2./64.,noise)
    bias=bench_witness.local_bias(data,table,np.floor(uv.min(0)).astype(int),np.ceil(uv.max(0)).astype(int),scale)
    witness=[]
    for ids in ((0,1,3,2),(4,5,7,6),(0,1,5,4),(2,3,7,6)):
        k=list(ids)
        face=pts[k]
        vertical,span=face[1]-face[0],face[3]-face[0]
        normal=np.cross(vertical,span)
        if normal@(face[0]-center)<0:normal=-normal
        need(np.linalg.norm(normal)>1.e-6,"bad_solid")
        normal/=np.linalg.norm(normal)
        d=normal@face[0]
        # Visible and not grazing from both physical viewpoints.
        if max(d,d-B*normal[0])>=0. or abs(normal@n)>.10:continue
        def extent(v):
            width=v[3]-v[0]
            up=v[1]-v[0]
            return abs(width[0]*up[1]-width[1]*up[0])/max(np.linalg.norm(width),np.linalg.norm(up),1.e-9)
        if min(extent(uv[k]),extent(rt[k]))<7.:continue
        lo=np.floor(uv[k].min(0)).astype(int);hi=np.ceil(uv[k].max(0)).astype(int)
        if min(lo)<0 or np.any(hi>q.shape[::-1]):continue
        mask=np.zeros(tuple((hi-lo)[::-1]),"u1")
        cv2.fillConvexPoly(mask,np.rint(uv[k]-lo).astype("i"),1)
        mask=cv2.erode(mask,np.ones((7,7),"u1"),borderValue=0)
        y,x=np.nonzero(mask)
        x+=lo[0];y+=lo[1]
        known=reliable(q[y,x],c[y,x])
        x,y=x[known],y[known]
        if x.size<24:continue
        rays=np.column_stack(((x-cx)/fx,(y-cy)/fy,np.ones(len(y))))
        null=-fx*B/b*(rays@n)
        solid=fx*B/d*(rays@normal)
        actual=q[y,x]/64.-dc
        gap=solid-null
        useful=(null>0.)&(gap>=2*scale)
        hit=useful&(abs(actual-solid)<1.)&(actual-null>2*scale)&(actual-null>.5*gap)
        # At least three samples in each separate ZNCC area. Count
        # only populated regions, not missing pixels or interpolants.
        tx=(x-lo[0])//11;ty=(y-lo[1])//11
        width=(hi[0]-lo[0]+10)//11
        blocks=tx+width*ty
        count=np.bincount(blocks,weights=useful)
        ok=np.bincount(blocks,weights=hit)
        use=count>=3
        good=(ok>=3)&(2*ok>count)
        labels=np.flatnonzero(good)
        # For weakly textured objects, evidence can occupy a connected part
        # of the wall. A single bad ZNCC footprint can straddle four bins.
        # Test spread in physical pixels as well as the number of cells.
        excess=actual-null-max(bias,0.)
        vote=hit&(excess>2*scale)&(excess>.5*gap)
        pop=np.bincount(blocks,weights=vote)
        active=np.flatnonzero((pop>=3)&(4*pop>=count))
        included=vote&np.isin(blocks,active)
        spans=(int(np.ptp(x[included])),int(np.ptp(y[included]))) if included.any() else (0,0)
        # Pixels outside the proposed solid must not support a similar
        # displacement of the entire desk.
        contact=np.median(gap[useful]) if useful.any() else 0.
        null_rate=surround(data,table,uv,scale,contact)
        witness.append(dict(samples=len(x),usable=int(useful.sum()),hits=int(hit.sum()),
                       bins=int(use.sum()),wins=int(good.sum()),cells=int((ok>=3).sum()),
                       rows=len(np.unique(labels//width)),cols=len(np.unique(labels%width)),
                       rows_raw=len(np.unique(ty[hit])),cols_raw=len(np.unique(tx[hit])),
                       median=float(np.median(actual-null)),gap=float(np.median(gap)),
                       sigma_px=scale,biased_hits=int(vote.sum()),active=len(active),span=list(spans),
                       active_rows=len(np.unique(active//width)),active_cols=len(np.unique(active%width)),
                       bias_px=bias,exterior=null_rate))
    need(witness,"no_visible_wall")
    return max(witness,key=lambda x:(accept(x),spread(x),x["wins"],x["hits"]))


def surround(data,table,uv,scale,gap):
    """Exterior rates for the same foreground test. Missing desk is not evidence."""
    q,c=data[2:]
    n,b,_,(fx,fy,cx,cy,B,dc)=table
    lo=np.floor(uv.min(0)).astype(int);hi=np.ceil(uv.max(0)).astype(int)
    y,x=np.mgrid[max(0,lo[1]-33):min(q.shape[0],hi[1]+33):3,
                 max(0,lo[0]-33):min(q.shape[1],hi[0]+33):3]
    edge=(x<lo[0]-7)|(x>=hi[0]+7)|(y<lo[1]-7)|(y>=hi[1]+7)
    null=-(fx*B/b)*(n[0]*(x-cx)/fx+n[1]*(y-cy)/fy+n[2])
    above=q[y,x]/64.-dc-null
    test=edge&reliable(q[y,x],c[y,x])&(null>0)
    if test.sum()<24:return 1.
    return float(np.mean(above[test]>max(2.*scale,.5*gap)))


def spread(v):
    # Require 4 supported patches in two directions and a foreground
    # fraction that exceeds the exterior clutter by at least 1/8.
    return (v["biased_hits"]>=24 and v["active"]>=4 and min(v["span"])>=11 and
            min(v["active_rows"],v["active_cols"])>=2 and
            v["biased_hits"]>v["usable"]*(v["exterior"]+.125))


def accept(v):
    return (v["hits"]>=24 and 4*v["hits"]>=v["usable"] and v["cells"]>=4 and
            min(v["rows_raw"],v["cols_raw"])>=2 and v["wins"]>=2 and v["median"]>v["sigma_px"])


def certify(box,data,table,noise):
    try:return dict(kind="point",**relief.certify(box,data,table,noise))
    except ValueError as err:
        if str(err)!="flat_or_unverified":raise
    v=side(box,data,table,noise)
    need(accept(v) or spread(v),"flat_or_unverified")
    return dict(kind="wall" if accept(v) else "patches",**v)
