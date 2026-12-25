"""Fixed-camera working-table measurement using an independently captured empty reference.

The reference is only a photometric background in rectified coordinates.
Depth and distance come from Q6, the current geometry and calibrated rays.
"""
import numpy as np
from .measure import geometry
from geometry_v10 import desk_lines,desk_pair,desk_pose,empty_support,empty_fit
from silhouette_seed_v10 import (need,FAIL,unpack,geometry as pose)


def box(p,scene,cam):
    p=np.asarray(p,float)
    need(p.shape==(6,) and np.isfinite(p).all(),"bad_pose")
    centre,R=pose(p,scene)
    axes=R.T*p[3:,None]
    code=np.column_stack([(np.arange(8)&b)>0 for b in (2,4,1)]).astype(float)
    xyz=centre+(code-.5)@axes
    return geometry(p[3:],xyz,cam,centre)


def solve(data,cam,reference):
    """Fit an independent view. Return the model and a private bundle for optional paired solving."""
    images=data[:2]
    rec,back=empty_support.seed(images,*data[2:],cam,reference)
    choices,diagnostic=desk_pose.proposals(images,*data[2:],rec,back)
    q0=choices[0][1]
    scene=unpack(rec["table"])
    try:obs,bad=empty_fit.observations(images,*data[2:],scene,q0,rec["sigma"],rec["desk"])
    except FAIL as exc:obs,bad=[],str(exc)
    fit,stats=desk_lines.solve(images,back,rec,q0,obs,kernel="smooth")
    model=dict(start=dict(rec,start=q0.tolist(),before=rec["start"]),fit=fit.tolist(),stats=stats,obs=obs)
    result=dict(box=box(fit,scene,cam),converged=bool(stats["converged"]),
                rerenders=[box(t,scene,cam) for t in (q0,)],
                matches=len(obs),method="fixed_empty",accuracy_verified=False)
    return result,(data,rec,back,model)


def pair(a,b,cam,*,linked=False):
    need(linked is True,"confirm_same_box")
    need(not all(np.array_equal(x,y) for x,y in zip(a[0],b[0])),"duplicate_exposure")
    fit=desk_pair.combine((a,b),"original")
    models=[box(p,unpack(v[1]["table"]),cam) for p,v in zip(fit["poses"],(a,b),strict=True)]
    need(np.allclose(models[0]["dims"],models[1]["dims"]),"mismatched_spans")
    return dict(box=models[1],previous=models[0],converged=bool(fit["converged"]),
                method="paired_fixed_empty",accuracy_verified=False)
