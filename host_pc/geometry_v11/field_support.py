"""Estimate a support plane from eight stationary native Q6/confidence pairs.

There is no metadata about objects, rooms, distance targets or camera height.
A vote selects a raw sample from the last exposure of its subset. A fitted
plane is not a source of replacement disparities or a cuboid observation.
"""
import numpy as np
from udp_contest_v9 import reliable
from tangent_cuboid_v9 import base
from .panels import need
from . import burst


def measurable(d,fb):
    return (d>fb/9000.)&(d<fb/135.)


def pool(q,c,cam,limit=12):
    h,w=q.shape[1:]
    fx,fy,b,cx,cy=(cam[k] for k in ("fx","fy","baseline_mm","cx","cy"))
    fb=fx*b
    native=reliable(q,c)
    disp=q.astype("f")/64.-cam["d_cx"]
    votes=(native & (abs(disp-disp[-1])<.25)).sum(0)
    d=disp[-1]
    # The confidence flags identify texture and ZNCC curvature. Neither
    # is a substitute for the board's valid code and confidence checks.
    stable=native[-1] & measurable(d,fb) & ((c[-1]&192)==192) & (votes>=3)
    y,x=np.nonzero(stable)
    cells=(y//limit)*((w+limit-1)//limit)+x//limit
    rng=np.random.default_rng(44013)
    priority=votes[y,x].astype(float)+rng.random(len(y))
    ranked=np.lexsort((-priority,cells))
    keys=ranked[np.unique(cells[ranked],return_index=True)[1]]
    need(len(keys)>=75,"sparse_confirmed_floor")
    y,x=y[keys],x[keys]
    rays=np.column_stack([(x-cx)/fx,(y-cy)/fy,np.ones_like(x)])
    return rays,d[y,x].astype(float),x,y,rng


def one(q,c,cam):
    h,w=q.shape[1:]
    fb=cam["fx"]*cam["baseline_mm"]
    rays,d,x,y,rng=pool(q,c,cam)
    ids=rng.integers(len(d),size=(5200,3))
    ids=ids[np.abs(np.linalg.det(rays[ids]))>.01]
    need(len(ids)>0,"poor_sample_span")
    normals=np.linalg.solve(rays[ids],d[ids,None])[:,:,0]
    mag=np.linalg.norm(normals,axis=1)
    proposals=normals[(normals[:,1]>.45*mag)&(normals[:,2]>.04*mag)&
                      (abs(normals[:,0])<.45*mag)&(mag>fb/4500.)&(mag<fb/60.)]
    need(len(proposals)>0,"no_ground_direction")
    tolerance=np.clip(.013*d,.12,.5)
    weight=.65+.6*(y>h*.55)+.2*(abs(x-cam["cx"])>.33*w)
    # Bound memory at both VGA and HD resolutions.
    best=-1.
    for start in range(0,len(proposals),192):
        p=proposals[start:start+192]
        residual=(rays.astype("f")@p.T.astype("f")-d[:,None].astype("f"))/tolerance[:,None].astype("f")
        mass=np.maximum(0.,1.-residual*residual).T@weight.astype("f")
        k=np.argmax(mass)
        if mass[k]>best:best=float(mass[k]);plane=p[k]
    for _ in range(5):
        error=(rays@plane-d)/tolerance
        weights=np.sqrt(weight)*np.maximum(0.,1-(error/2.)**2)
        plane,_,rank,_=np.linalg.lstsq(rays*weights[:,None],d*weights,rcond=None)
        need(rank==3,"floor_singular")
    # A ray above the horizon cannot hit the floor in front of either camera.
    # Use exactly the native range of pool() on *both* sides of the vote.
    # A measured wall cannot add votes for the ground just behind the horizon.
    predicted=rays@plane
    visible=measurable(predicted,fb)
    eligible=int(visible.sum())
    residual=d-predicted
    accepted=visible&(abs(residual)<tolerance)
    n=int(accepted.sum())
    need(n>=max(50,eligible*.12),"weak_floor_consensus")
    u,v=x[accepted],y[accepted]
    need(np.ptp(u)>.42*w and np.ptp(v)>.19*h and (v>.55*h).sum()>=30,"no_lower_span")
    counts=np.histogram(u,6,(0,w))[0]
    need((counts>=4).sum()>=4,"no_horizontal_span")
    magnitude=np.linalg.norm(plane)
    normal=plane/magnitude
    need(normal[1]>.45 and normal[2]>.04 and abs(normal[0])<.45,"wall_or_ceiling")
    sigma=max(1./64.,1.4826*float(np.median(abs(residual[accepted]-np.median(residual[accepted])))))
    return plane,dict(sigma_px=sigma,selected=n,total=len(d),eligible=eligible,height_mm=float(fb/magnitude),
                 down_deg=float(np.rad2deg(np.arcsin(normal[2]))),normal=(-normal).tolist())

def estimate(frames,cam):
    """Use two disjoint four-frame fits to challenge the full-burst plane."""
    need(len(frames)==8,"eight_native_frames_required")
    motion=burst.check([(f["raw_left"].copy(),f["raw_right"].copy()) for f in frames])
    need(motion<=1.,"moved_surface")
    q=np.stack([f["disp_q"] for f in frames])
    c=np.stack([f["conf"] for f in frames])
    need(q.ndim==3 and q.shape==c.shape and q.dtype==np.uint16 and c.dtype==np.uint8,
         "invalid_depth")
    plane,report=one(q,c,cam)
    h,w=q.shape[1:]
    corners=np.array([[(u-cam["cx"])/cam["fx"],(v-cam["cy"])/cam["fy"],1.]
                      for u in (0,w-1) for v in (h//2,h-1)])
    halves=[one(q[s],c[s],cam) for s in (slice(4),slice(4,None))]
    variations=[float(np.max(abs(corners@(p-plane)))) for p,_ in halves]
    need(max(variations)<=max(.5,3.*report["sigma_px"]),"inconsistent_floor")
    scene,noise=base(q[-1],c[-1],cam,(report["normal"],report["height_mm"],report["sigma_px"]))
    return scene,noise,dict(report,split_error_px=variations,splits=[a for _,a in halves],
                            change=motion,measurement_verified=False)
