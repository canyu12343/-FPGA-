"""An optional B-to-C request can name axes but cannot supply dimensions.

Rank only the original planner's legal moves. Predictions are for observation
planning, never evidence for the shape, identity or routing decision.
"""
from dataclasses import replace
from math import erfc, sqrt

import numpy as np

from ...joint import lines
from ...optics.projective import Pose
from ...panels import need
from ...quality import pose_advice as q
from .. import tour
from ..registration import leverage
from . import Target, EPS, choose


CODES = ('L', 'W', 'H', 'LW', 'LH', 'WH', 'LWH')


def uncertainty(pose):
    """One-pixel localization model. Free 6D pose for each exposure group."""
    order=[1,2,0] if pose.side[1]>=pose.side[2] else [2,1,0]
    xyz=pose.points()
    ids=sorted({k for i,j,_ in lines.visible(xyz,pose.cam) for k in (i,j)})
    need(len(ids)>=6, 'need_two_faces')
    J=leverage.physical_jacobian(pose,order)
    P=leverage.precision(J[:,ids])
    v=np.diag(np.linalg.inv(P))
    need(np.all(np.isfinite(v)) and np.min(v)>0, 'singular_view')
    return np.sqrt(v)


def median90(scales):
    """90th percentile of |median| under independent centered normal errors."""
    x,y,z=(float(s)*sqrt(2.) for s in scales)
    lo,hi=0.,max(x,y,z)*2
    for _ in range(30):
        t=.5*(hi+lo)
        a,b,c=.5*erfc(t/x),.5*erfc(t/y),.5*erfc(t/z)
        # Either tail exceeds t if at least two samples exceed it.
        if a*b+b*c+c*a-2*a*b*c>.05:
            lo=t
        else:
            hi=t
    return hi


class _One:
    """Restrict an already validated 2-stop arc without inventing a target."""
    count=2
    nearly=False

    def __init__(self,arc,original):
        self.yaw=arc.yaw
        self.radius=int(original.tolerance/q.STEP)
        self.width,self.gap,self.out=arc.routes(radius=self.radius)
        self.active=None

    def routes(self,*,radius):
        if radius!=self.radius:
            return np.zeros_like(self.width),self.gap,self.out
        only=np.zeros_like(self.width)
        only[self.active]=self.width[self.active]
        return only,self.gap,self.out


def options(visits,cam,issued,original,printed):
    """Use the measured A and B. Do not change A or infer a target B."""
    need(len(visits)==2 and isinstance(original,Target) and isinstance(issued,Target)
         and original.final_px is None and issued.final_px is not None,'not_third_stop')
    arc=tour.Arc(visits[-1].corners,cam,[v.shape for v in visits])
    if arc.nearly:
        return {}
    if printed:
        from ..first_view.printed import _panels
        sides=_panels(visits[-1].corners,cam)
        arc.witness &= sides==sides[tour.ZERO]
    single=_One(arc,original)
    # Even if a wider hand interval became feasible at B, never trade away
    # the third-stop face width promised at A just to improve one axis.
    floor=issued.final_px
    result={}
    offsets=np.arange(-single.radius,single.radius+1)
    for j in np.flatnonzero(single.width>=floor):
        single.active=j
        target=choose(single)
        need(target is not None and target.tolerance==original.tolerance,'invalid_command')
        result[target.turn]=(target,tour.ZERO+tour.DELTA[j]+offsets)
    need(original.turn in result and result[original.turn][0]==original,'different_target')
    return result


def rank(visits,cam,options_,code):
    """Worst marginal error over the WHOLE hand interval, not just its midpoint."""
    need(type(code) is str and code in CODES,'unknown_axis')
    active=['LWH'.index(ch) for ch in code]
    first,second=(Pose.read(v.corners,cam) for v in visits)
    a,b=uncertainty(first),uncertainty(second)
    banks=tour._rotation(second)
    values={}
    metrics={}
    for turn,(_,indices) in options_.items():
        worst=np.zeros(3)
        for index in indices:
            if index not in values:
                trial=replace(second,axes=banks[index])
                c=uncertainty(trial)
                values[index]=np.array([median90(t) for t in zip(a,b,c,strict=True)])
            worst=np.maximum(worst,values[index])
        metrics[turn]=(float(max(worst[active])),float(max(worst)))
    return metrics


def refocus(state,receipt,cam,issued,code,*,printed):
    """Return a new session AND its matching receipt, or preserve both.

    This call is sync under the visit lock only at the second accepted
    observation. It has no access to exposures, labels or bin dimensions.
    """
    if not (type(code) is str and code in CODES and state and len(state.visits)==2
            and receipt.get('total')==2 and receipt.get('feedback') is True
            and receipt.get('accuracy_verified') is False and state.guided
            and state.target and receipt.get('next_view')==state.target.receipt()
            and receipt.get('next')==state.token):
        return state,receipt
    try:
        base=state.target.turn
        candidates=options(state.visits,cam,issued,state.target,printed)
        if len(candidates)<2:
            return state,receipt
        risk=rank(state.visits,cam,candidates,code)
        bound,whole=risk[base]
        # Maximal per-axis error across all sides must not increase. No
        # automatic changes for a numerical tie or an ambiguous square base.
        better=[k for k,(x,y) in risk.items() if x<bound*(1.-EPS) and y<=whole*(1.+1.e-12)]
        if not better:
            return state,receipt
        j=min(better,key=lambda k:(risk[k],-candidates[k][0].face_px,abs(k)))
        target=candidates[j][0]
        return replace(state,target=target),dict(receipt,next_view=target.receipt(),
                view_priority=dict(axes=code,stop=3,forecast=True,metric_authorized=False))
    except (ValueError,ArithmeticError,np.linalg.LinAlgError,IndexError,KeyError,TypeError):
        return state,receipt
