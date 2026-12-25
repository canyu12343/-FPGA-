"""Projection-only help when a pose or edge cannot be confirmed.

Return a few CURRENT left pixels with conflicting Q6 observations. A guide
is neither a measurement nor a location. Never feed it into a later solve.
"""
import numpy as np
from udp_contest_v9 import reliable
from . import panels

# Sample at cell centres. Do not let the support contact or the edge of a
# sloping side contribute the same rows as a broad foreground obstruction.
NX,NY=21,17
SX,SY=np.meshgrid((np.arange(NX)+.5)/NX,(np.arange(NY)+.5)/NY)


def guide(points,cam,data):
    """The order is bottom-left, bottom-right, top-right, top-left."""
    verts=np.asarray(points,dtype=float)
    if verts.shape!=(4,3) or not np.isfinite(verts).all() or np.any(verts[:,2]<=0):return None
    edge=verts[[1,3]]-verts[0]
    if np.max(abs(verts[2]-verts[0]-edge.sum(axis=0)))>.02:return None
    uv=panels.project(verts,cam)
    rev=panels.project(verts,cam,1)
    for corners in (uv,rev):
        if not np.isfinite(corners).all() or np.any((corners<3.)|(corners>=[637.,477.])):return None
        a,b=corners[[1,3]]-corners[0]
        if min(np.linalg.norm(a),np.linalg.norm(b))<18. or abs(a[0]*b[1]-a[1]*b[0])<660.:return None
    normal=np.cross(edge[0],edge[1])
    span=normal@verts[0]
    if abs(span)<1.e-6:return None
    xyz=verts[0]+SX[...,None]*edge[0]+SY[...,None]*edge[1]
    u,v=np.rint(panels.project(xyz.reshape(-1,3),cam)).astype(int).reshape(NY,NX,2).transpose(2,0,1)
    codes,conf=data[2][v,u],data[3][v,u]
    sample=codes/64.-cam["d_cx"]
    ok=reliable(codes,conf)&(sample>0.)
    fb=cam["fx"]*cam["baseline_mm"]
    expected=fb/span*((u-cam["cx"])/cam["fx"]*normal[0]+(v-cam["cy"])/cam["fy"]*normal[1]+normal[2])
    layer=ok&(abs(sample-expected)<1.)
    n,p=int(ok.sum()),int(layer.sum())
    # Require multiple independently occupied cells along both axes.
    bins=np.minimum((SX*3).astype(int),2)+3*np.minimum((SY*3).astype(int),2)
    covered=(np.bincount(bins[layer],minlength=9).reshape(3,3)>=5)
    if (n<96 or p<max(64,.48*n) or covered.sum()<5 or not covered.any(0).all() or
            not covered.any(1).all()):return None

    closer=ok&(sample-expected>np.maximum(2.,.05*expected))
    pad=np.pad(closer,1)
    count=sum(pad[y:y+NY,x:x+NX].astype("i") for x in range(3) for y in range(3))
    collision=closer&(count>=4)
    mark=[]
    if int(collision.sum())>=6:
        # Show one original pixel in each affected cell. The displayed
        # coordinates and code correspond to each other, never a mean depth.
        for gy in range(0,NY,3):
            for gx in range(0,NX,3):
                b=np.argwhere(collision[gy:gy+3,gx:gx+3])
                if not len(b):continue
                y,x=b[len(b)//2]+[gy,gx]
                mark.append([int(u[y,x]),int(v[y,x]),int(codes[y,x])])
    return dict(left=np.round(uv,2).tolist(),right=np.round(rev,2).tolist(),
                agrees=p,known=n,cells=int(covered.sum()),near=mark)


def checked(h):
    try:
        if set(h)!={"left","right","agrees","known","cells","near"}:return False
        xy=np.asarray([h["left"],h["right"]],float)
        if (xy.shape!=(2,4,2) or not np.isfinite(xy).all() or (xy<2).any() or
                (xy>=[638.,478.]).any()):return False
        p,n,k=h["agrees"],h["known"],h["cells"]
        if not (all(type(x) is int for x in (p,n,k)) and
                96<=n<=NX*NY and max(64,.48*n)<=p<=n and 5<=k<=9):return False
        pts=h["near"]
        return (type(pts) is list and len(pts)<=42 and
                all(type(x) is int and type(y) is int and type(q) is int and
                    0<=x<640 and 0<=y<480 and 0<q<6144 for x,y,q in pts) and
                len({(x,y) for x,y,q in pts})==len(pts))
    except (ValueError,TypeError,KeyError,OverflowError):return False
