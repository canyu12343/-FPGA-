"""Solvers for on-device-shaped replay. No board access or release authority."""
from dataclasses import dataclass

import numpy as np

from udp_contest_v9 import reliable
from ... import measure
from ...panels import need
from ...v19 import acquire
from ...v20 import hd_probe
from .. import assess, guided


@dataclass(frozen=True)
class Proposal:
    seed: object
    local: object
    why: str


class Measured:
    """Call the existing probe on exactly its original set of sampled rays.

    A single desk owner accesses the scratch map. Every ray that the
    unmodified veto can read is overwritten on every observation. All other
    locations stay invalid. No projected value is substituted for Q6.
    """
    def __init__(self,cam,model):
        self.probe = hd_probe.prepare_q6(cam,model)
        need(bool(self.probe.faces),'no_surface')
        self.ys = np.concatenate([p.y for p in self.probe.faces])
        self.xs = np.concatenate([p.x for p in self.probe.faces])
        self.mask = np.zeros(self.probe.shape,bool)

    def __call__(self,q,conf):
        need(q.shape==conf.shape==self.probe.shape and q.dtype==np.uint16
             and conf.dtype==np.uint8,'invalid_depth')
        ix = self.ys,self.xs
        self.mask[ix] = reliable(q[ix],conf[ix])
        return self.probe(q,self.mask)


def profile(frames,cam):
    chart,meta,ev = assess.evidence(frames,cam)
    seed = assess.nominate(cam,chart,meta,ev,{})
    try:
        return Proposal(seed,assess.confirm(seed,frames,cam,ev,chart),'observed')
    except measure.NUMERIC as exc:
        return Proposal(seed,None,str(exc)[:68] or 'unobserved')


def stationary_vga(session):
    """Accelerate full-frame nomination on stationary VGA captures only."""
    def run(frames,cam):
        need((cam['width'],cam['height'])==(640,480),'requires_vga')
        optics = {k:cam[k] for k in measure.PARAMS}
        state = session.cold(frames,optics,trace={})
        checked = acquire.reviewed(state,frames,'refine')
        model = checked.proposal
        return Proposal(model,hd_probe.geometry(model,cam),'observed')
    return run


def solve(fn,frames,cam,prior):
    """Run only on the worker. All expensive pose and planning stay here."""
    try:
        result = fn(frames,cam)
        seed = result.seed
        need(seed is not None,'missing_geometry')
        corners = np.asarray(seed['corners'],float).copy()
        follow = prior is not None
        if follow:
            previous,action = prior
            guided.check_turn(previous,corners,cam,action)
        # At most one guided turn. An exception in planning cannot promote
        # a rejected shape. No joint fit is ever substituted for the local one.
        command = guided.target(seed,cam,[]) if not follow else None
        if command and command['action']=='turn':
            cue = (corners,command)
        else:
            cue = None
        if result.local is None:
            return dict(reason=result.why,model=None,cue=cue,follow=follow)
        need(seed['method'] in ('walls','facets','top'),'unsupported_family')
        need(np.allclose(corners,result.local['corners'],atol=1.e-6,rtol=0.),
             'detached_seed')
        model = dict(hd_probe.geometry(result.local,cam),method=seed['method'])
        return dict(reason='observed',model=model,cue=cue,follow=follow,
                    check=Measured(cam,model))
    except measure.NUMERIC as exc:
        return dict(reason=str(exc)[:68] or 'need_new_view',model=None,cue=None,follow=False)
