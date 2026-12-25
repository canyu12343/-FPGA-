"""Current-exposure veto for occlusion of a fitted rigid parcel.

The nearest possible surface in a convex cuboid cannot be closer than its
nearest vertex. A second check compares adjacent exterior pixels to the
continuation of the upright front. Use FPGA Q6 only. This is a veto, never
an instruction to expand a box, infer a hidden span or fill depth holes.
"""
import numpy as np
from udp_contest_v9 import reliable

# Bit convention of measure.geometry for a rectangular solid.
EDGES=np.array([(i,i|b) for b in (1,2,4) for i in range(8) if not i&b])
PROBES=np.array([-7.,-4.,-1.,2.,5.,8.])
COLS=17


def blocked(obs):
    n=obs["rows"]
    return (max(obs["outside_l"],obs["outside_r"])*3>=n or
            max(obs["left"],obs["right"])*4>=n or obs["cross"]*3>=n or
            obs["interior"]*10>=n*COLS)


def valid(obs):
    try:
        if set(obs)!={"rows","left","right","cross","interior","trusted","outside_l","outside_r"}:return False
        if not all(type(v) is int and v>=0 for v in obs.values()):return False
        n=obs["rows"]
        return (4<=n<=25 and max(obs["left"],obs["right"],obs["cross"],obs["outside_l"],obs["outside_r"])<=n
            and obs["interior"]<=obs["trusted"]<=n*COLS and obs["cross"]*2<=obs["interior"])
    except (TypeError,ValueError,OverflowError):return False


def observe(box,q,conf,cam):
    corners=np.asarray(box["corners"],dtype=float)
    points=np.asarray(box["left"],dtype=float)
    if (corners.shape!=(8,3) or points.shape!=(8,2) or q.shape!=(480,640) or conf.shape!=q.shape or
            np.min(corners[:,2])<=0. or not np.isfinite(points).all() or not np.isfinite(corners).all()):
        raise ValueError("bad_geometry")
    dmax=cam["fx"]*cam["baseline_mm"]/corners[:,2].min()
    limit=cam["d_cx"]+dmax+max(2.,.05*dmax)
    # Horizontal sections of the convex hull. Intersections with hidden
    # edges lie inside the same interval. Leave the support contact alone.
    top=float(points[:,1].min())
    height=float(np.ptp(points[:,1]))
    rows=np.unique(np.rint(top+height*np.linspace(.12,.84,25)).astype(int))
    i,j=EDGES.T
    a=points[i]
    gap=points[j]-a
    v=(rows[:,None]-a[:,1])/np.where(abs(gap[:,1])>1.e-9,gap[:,1],1.)
    hit=(v>=0)&(v<=1)&(abs(gap[:,1])>1.e-9)
    x=a[:,0]+v*gap[:,0]
    lo=np.min(np.where(hit,x,np.inf),axis=1)
    hi=np.max(np.where(hit,x,-np.inf),axis=1)
    good=(hi-lo>=12.)
    rows,lo,hi=rows[good],lo[good,None],hi[good,None]
    if len(rows)<4:raise ValueError("insufficient_projection")
    inner=lo+(hi-lo)*np.linspace(.08,.92,COLS)
    probe=np.hstack((lo-PROBES,hi+PROBES,inner))
    u=np.rint(probe).astype(int)
    y=rows[:,None]
    inside=(u>=0)&(u<640)&(y>=0)&(y<480)
    x=u.clip(0,639)
    y=y.clip(0,479)
    codes=q[y,x]
    trust=reliable(codes,conf[y,x])&inside
    near=trust&(codes>limit*64.)
    # Require a coherent nearer layer straddling a side. A nearby cable
    # outside the model or isolated speckle cannot by itself veto a fit.
    sides=near[:,:12].reshape(len(rows),2,6)
    conflict=(sides[:,:,:3].any(2)&sides[:,:,3:].any(2)&(sides.sum(2)>=3))
    # A foreground occluder can define a sharp apparent edge with *all*
    # of its samples just outside a shortened fit. Test the front plane
    # continued along the same rays. A normal return face recedes behind it.
    w=corners[4]-corners[0]
    front=float(corners[0]@w)
    if not np.isfinite(front) or front<=0.:raise ValueError("invalid_front")
    pred=(w[0]*(u[:,:12]-cam["cx"])/cam["fx"]+w[1]*(y-cam["cy"])/cam["fy"]+w[2])
    pred*=cam["fx"]*cam["baseline_mm"]/front
    limit=cam["d_cx"]+pred+np.maximum(.5,pred*.01)
    closer=(trust[:,:12]&(pred>0.)&(codes[:,:12]>64.*limit)).reshape(len(rows),2,6)
    curtain=(closer[:,:,3]&closer[:,:,4:].any(axis=2))
    body=near[:,12:]
    across=(body[:,1:]&body[:,:-1]).any(axis=1)
    return dict(rows=len(rows),left=int(conflict[:,0].sum()),right=int(conflict[:,1].sum()),
        outside_l=int(curtain[:,0].sum()),outside_r=int(curtain[:,1].sum()),
        cross=int(across.sum()),interior=int(body.sum()),trusted=int(trust[:,12:].sum()))


def check(result,cam,data):
    if not result.get("box"):return result
    proof=observe(result["box"],data[2],data[3],cam)
    if not valid(proof):raise ValueError("bad_visibility")
    if blocked(proof):
        return dict(method="carton",engine=result["engine"],reason="occluded_carton",visibility=proof)
    return dict(result,visibility=proof)
