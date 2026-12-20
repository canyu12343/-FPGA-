"""Sensitivity to the assumed rectified cameras, conditional on fixed image features.

Use disparity d = uL-uR, with the principal-point difference counted once.
The corners carry nominal 3-D coordinates and are projected to idealized
observations. Hidden corners extrapolate a fitted shape. This does not prove
corner visibility or model agreement, nor re-solve the changing optics.
"""
from itertools import product
from workstation_depth_v9 import np

KEYS=("fx","fy","cx","cy","baseline_mm","d_cx")
# Engineering excursions only. Replace with measured covariance for field work.
TEST=(.002,.002,.45,.35,.045,.04)
SIGNS=np.array(list(product((-1.,1.),repeat=6)))
EDGE=np.asarray([[(k,k^j) for k in range(8) if not (k&j)] for j in (4,2,1)])


def extent(points):
    d=points[:,EDGE[...,0]]-points[:,EDGE[...,1]]
    a=np.mean(np.linalg.norm(d,axis=-1),axis=2)
    a[:,:2]=np.sort(a[:,:2],axis=1)[:,::-1]
    return np.column_stack((a,a.prod(1)))


def sensitivity(model,cam,excursion=TEST):
    """Evaluate L/W/H/V for 64 extreme camera profiles, in percent."""
    c=np.asarray([cam[k] for k in KEYS],dtype=float)
    v=np.asarray(model["corners_xyz_mm"],dtype=float)
    e=np.array(excursion,dtype=float,copy=True)
    if (v.shape!=(8,3) or c.shape!=(6,) or e.shape!=(6,) or
        not all(np.isfinite(t).all() for t in (c,v,e)) or np.any(e<0.) or
        np.any(v[:,2]<=0) or np.any(c[[0,1,4]]<=0)):
        raise ValueError("invalid_sensitivity_inputs")
    fx,fy,cx,cy,B,dc=c
    uv=v[:,:2]/v[:,2:]*[fx,fy]+[cx,cy]
    if (np.shape(model["corners_px"])!=(8,2) or
        not np.allclose(uv,model["corners_px"],rtol=0.,atol=1.e-6)):
        raise ValueError("different_left_projection")
    disparity=fx*B/v[:,2]+dc
    base=extent(v[None])[0]
    e[:2]*=c[:2]
    profiles=c+SIGNS*e
    a,b,x,y,r,s=profiles.T[:,:,None]
    if np.any(disparity<=s) or np.min(profiles[:,[0,1,4]])<=0. or np.min(base)<=0.:
        raise ValueError("uncertain_corners")
    Z=a*r/(disparity-s)
    perturbed=np.stack(((uv[:,0]-x)*Z/a,(uv[:,1]-y)*Z/b,Z),axis=-1)
    delta=100.*(extent(perturbed)/base-1.)
    shift=np.linalg.norm(perturbed.mean(1)-v.mean(0),axis=-1)
    if not np.isfinite(delta).all() or not np.isfinite(shift).all():raise ValueError("unbounded_scale")
    return dict(samples=len(profiles),assumed_excursions=list(map(float,excursion)),
                negative_pct=delta.min(0).tolist(),positive_pct=delta.max(0).tolist(),
                worst_pct=abs(delta).max(0).tolist(),center_shift_mm=float(shift.max()))

