"""Fixed synthetic cameras, poses and envelope. No box labels or records."""
from dataclasses import replace
from types import SimpleNamespace as NS
from test_arc import VGA,HD,fixture,sample,rotate,q
from geometry_v11.v20 import aimed
from geometry_v11.v20.aimed import priority as p
from geometry_v11.v20.first_view import printed
from geometry_v11.studio.repeated import Series
import numpy as np


def step(points,cam,angle):
    k=round(angle/q.STEP)
    assert abs(angle-k*q.STEP)<1.e-9
    return rotate(points,cam,k)


def cases():
    # Two independent distance sweeps. The 720p rig is only a projection test.
    for cam,start in ((VGA,900.),(dict(HD,baseline_mm=30.4),1500.)):
        for k in range(4):
            z=start+k*(300. if cam==VGA else 500.)
            for span in (128.,210.,290.):
                for angle in (22.,29.,36.,47.,55.,64.,71.):
                    sign=-1 if (int(angle)+k)%2 else 1
                    obj=fixture(cam,angle*sign,depth=z,width=span,x=sign*60.,
                                tilt=(7.,19.)[k%2],roll=sign*4.)
                    yield cam,np.array(obj['corners'])


def pair(cam,a,strict,offset=0):
    make=printed.plan if strict else aimed.plan
    first=sample(a,cam)
    aimed.check_view(a,cam,first)
    prior=make(a,cam,[first])
    if prior is None:
        return
    b=step(a,cam,prior.turn+prior.tolerance*offset)
    second=sample(b,cam)
    prior.check(a,b,second,cam)
    aimed.check_view(b,cam,second)
    if strict:
        printed.check_arrival(a,b,cam,[first],second,prior)
    command=make(b,cam,[first,second])
    if command is None:
        return
    visits=(NS(corners=a,shape=first),NS(corners=b,shape=second))
    state=Series(visits,'one-opaque-series',123.,True,command)
    receipt=dict(phase='recorded',feedback=True,accuracy_verified=False,
                 next=state.token,next_view=command.receipt(),total=2)
    return state,receipt,cam,prior,strict


def check_landings(state,cam,strict):
    t=state.target
    first,second=state.visits
    b=second.corners
    angles=np.arange(-t.tolerance,t.tolerance+q.STEP/2,q.STEP)
    for offset in angles:
        c=step(b,cam,t.turn+offset)
        landed=sample(c,cam)
        t.check(b,c,landed,cam)
        current=[first.shape,second.shape]
        aimed.mv.novelty(current,landed)
        if strict:
            printed.check_arrival(b,c,cam,current,landed,t)
        assert aimed.check_view(c,cam,landed)['sufficient']
    return len(angles)
