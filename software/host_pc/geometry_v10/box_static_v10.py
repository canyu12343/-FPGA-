"""One stereo exposure. Fit coupled optical strips after a current-frame
plane estimate. There is no search for dense correspondences on the host.
The fixed internal scale conditions a least squares problem only.
"""
from . import box_table_v10 as table
from . import profiled_panels as solver
import numpy as np
from desk_registration_v9 import transport,register as sparse
from .box_register_v10 import register
from silhouette_seed_v10 import scene_dict
UNIT=32.
FACT=np.array([UNIT,UNIT,1.,UNIT,UNIT,UNIT])
def setup(t,U,q):
    c=t.cam
    record=dict(table=dict(n=(-t.down).tolist(),b=t.distance*UNIT,
            cam=[c.fx,c.fy,c.cx,c.cy,UNIT,c.dc]),sigma=t.noise,
            desk=dict(shift_y_px=0.,sigma_px=max(.018,.18*t.noise)))
    sc=solver.unpack(record["table"])
    R=sc[2].T@U
    p=q.copy()
    p[:2]=R@p[:2]
    p[2]+=np.arctan2(R[1,0],R[0,0])
    p*=FACT
    xyz=table.model(q,t,U)[0]
    C,A=solver.geometry(p,sc)
    if np.max(abs(xyz.mean(0)-C/UNIT))>1.e-5:raise ValueError("basis")
    return record,sc,p,R

def align(frames,t,U,seed):
    a,b,q6,conf=frames
    _,sc,p,_=setup(t,U,seed)
    try:new,detail=register((a,b),q6,conf,sc,p,t.noise)
    except solver.FAIL:
        new,detail=sparse((a,b),q6,conf,sc,p,t.noise)
        detail['model']='limited_support'
    start=transport(p,sc,new)
    record=dict(table=scene_dict(new),sigma=t.noise,desk=detail)
    return record,new,start

def observed(frames,t,U,seed):
    a,b,q6,conf=frames
    record,sc,p,R=setup(t,U,seed)
    obs,dropped=solver.observations((a,b),q6,conf,sc,p,t.noise,record['desk'])
    return record,sc,p,R,obs,dropped
def refine(frames,t,U,seed):
    a,b,q6,conf=frames
    output={}
    try:
        try:
            record,sc,p=align(frames,t,U,seed)
            output['reg']=record["desk"]
        except solver.FAIL as ex:
            output["desk_reject"]=str(ex)
            record,sc,p,_=setup(t,U,seed)
        try:
            obs,issues=solver.observations((a,b),q6,conf,sc,p,t.noise,record['desk'])
        except solver.FAIL as ex:
            obs=[]
            output["anchors"]=str(ex)
        fit,diag=solver.solve(frames[:2],record,p,obs)
        if not table.shape_ok(fit/FACT,t):raise ValueError("shape")
        out=pack(fit/FACT,sc,t,U)
        return out,dict(output,accepted=True,steps=diag['steps'],converged=bool(diag['converged']),
                        axes=[int(x['axis']) for x in obs],moved=diag['moved'],blur=diag['blur'])
    except solver.FAIL as ex:
        return seed,dict(output,accepted=False,reason=str(ex)[:80])

def pack(q,sc,t,U):
    # Adapt the canonical horizontal frame to the representation used by
    # live rendering. All lengths and centres remain in baseline units.
    cam=t.cam
    t.down=-sc[0].copy()
    t.distance=float(sc[1]/UNIT)
    unit=t.down*cam.fx/t.distance
    t.p=np.array([unit[0]/cam.fx,unit[1]/cam.fy,unit[2]+cam.dc])
    t.p[2]-=t.p[:2]@cam.origin
    yy,xx=np.ogrid[:160,:214]
    t.prediction=xx*(3*t.p[0])+yy*(3*t.p[1])+t.p[2]
    U[:,:]=table.basis(t)
    R=U.T@sc[2]
    v=q.copy()
    v[:2]=R@q[:2]
    v[2]+=np.arctan2(R[1,0],R[0,0])
    return v

