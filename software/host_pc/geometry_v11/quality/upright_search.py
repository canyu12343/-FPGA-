"""Upright stereo metrology from angular features and verified native returns.

No pixel, time stamp, reference, scale, truth or class label crosses scenes.
This physical experiment is separate from the live release policy.
"""
from collections import Counter
from dataclasses import dataclass
import numpy as np
from .. import burst,field_solve,measure
from ..joint import facets,uprights,lines
from ..optics import native,support
from ..panels import need
from . import edge_steps,horizon_fit as hf,solid_evidence,visibility


@dataclass
class Proposal:
    fit:dict
    base:dict
    strength:float
    evidence:dict
    scan:object
    index:int


def validate(frames,c,ev,cols,box):
    """Reject flat, cropped, over-extended or unmeasured outlines."""
    corners=np.array(box["corners"])
    outline=facets.outlines(c,ev.eyes,box)
    need(outline["boundary"]>.28 and outline["corner"]>.25 and
         outline["short_arc"]>.15 and outline["fold"]>.12,"broken_outline")
    steps=facets.continuation(c,cols,corners)
    need(max(steps)<=4,"wall_continues")
    solid_evidence.check(box,c.cam,ev.eyes,ev.observed)
    witness=field_solve.witness(corners,frames,c.cam)
    flat=facets.flat_challenge(c.cam,corners,*ev.observed)
    need(flat["gain_px"]>2./64.,"single_plane_explains_corner")
    visibility.check(frames,c.cam,box)
    return dict(steps=steps,flat=flat,outline=outline,observations=witness)


def triples(chart,ev,cols,mode,limit=5):
    # Keep a pure gradient hypothesis along with proposals that have high
    # column coverage. A pale wall may have reliable returns near its rim only.
    peaks=uprights.transitions(chart,ev.eyes,cols,mode)
    if len(peaks)<3:return []
    normal=hf.nominees(chart,ev,cols,mode,limit)
    strongest=np.sort([p[0] for p in peaks[:3]])
    if all(np.max(abs(strongest-e))>1. for e,_ in normal):
        x=cols.x[mode.columns]
        cover=np.mean((x>strongest[0]-4.)&(x<strongest[2]+4.))
        quality=np.prod([p[1] for p in peaks[:3]])**.36
        normal.append((strongest,quality*cover**3))
    return normal


def propose(c,ev,cols,mode):
    candidates=[]
    for edges,w in triples(c,ev,cols,mode):
        try:
            scan=hf.sweep(c,ev,cols,mode,edges)
            k=int(scan.score.argmax())
            base=scan.pose(c,k)
            root=facets.outlines(c,ev.eyes,base)
            box,state=edge_steps.refine(c,ev,scan,k)
            fit=facets.outlines(c,ev.eyes,box)
            # No absolute brightness or size priors. Both upright edges, the
            # central fold and the matched boundary curves must contribute.
            quality=fit["score"]**2*np.sqrt(max(0.,fit["fold"])*root["score"])
            strength=float(quality*scan.score[k]*w)
            trace=dict(weight=float(w),support=float(scan.q[k]),angular=float(scan.score[k]),
                       foot=float(scan.foot_signal[k]),roof=float(scan.roof_signal[k]),
                       angle=float(np.degrees(state[5])),vertical_shift=float(state[7]))
            candidates.append(Proposal(box,base,strength,trace,scan,k))
        except measure.NUMERIC:
            continue
    return candidates


def choose(frames,c,ev,cols,ordered):
    valid=[]
    failed=Counter()
    for entry in ordered:
        if valid and entry.strength<.78*valid[0].strength:break
        try:
            proof=validate(frames,c,ev,cols,entry.fit)
        except measure.NUMERIC as e:
            failed[str(e)[:72]]+=1
            continue
        entry.evidence.update(flat_gain=proof["flat"]["gain_px"])
        valid.append(entry)
    need(valid,next(iter(failed),"no_supported_corner"))
    winner=valid[0]
    for alternative in valid[1:]:
        a,b=winner.fit,alternative.fit
        need(max(abs(np.log(np.asarray(a["dims"])/b["dims"])))<.075 and
             np.linalg.norm(np.asarray(a["xyz"])-b["xyz"])<.025*a["rig_range_mm"],"competing_solids")
    return winner


def search(frames,cam):
    need(native.connect(),"native_unavailable")
    motion=burst.check([(f["raw_left"].copy(),f["raw_right"].copy()) for f in frames])
    need(motion<=1.,"moved_surface")
    ev=native.Evidence(frames)
    c,plane=support.fit(ev,cam,motion)
    cols=uprights.accumulate(c,*ev.observed)
    possibilities=[]
    for mode in cols.modes(limit=2):
        possibilities.extend(propose(c,ev,cols,mode))
    winner=choose(frames,c,ev,cols,sorted(possibilities,key=lambda x:-x.strength))
    return dict(winner.fit,diagnostic=winner.evidence),winner,c,ev
