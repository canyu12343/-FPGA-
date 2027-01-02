"""A causal, non-publishing experiment. No hardware, labels or scene generator.

An observed placement can guide a second one. Three *verified* placements
can additionally test a shape transfer, but none can replace an absent
current observation. For a real measurement an external continuity witness,
calibration and fresh hardware exposure checks would still be mandatory.
"""
from dataclasses import dataclass
from hashlib import sha256
from time import perf_counter

import numpy as np

from ... import measure
from ...panels import need
from ...v20 import aimed, hd_probe
from ...v20.registration import faces
from .. import assess, next_view, three_stop


def signature(frames):
    keys = frozenset(sha256(f[k].tobytes()).digest() for f in frames
                     for k in ('raw_left','raw_right'))
    need(len(frames) == 8 and len(keys) == 16,'repeated_eye')
    return keys


def patches(frames,box,cam):
    def mean(k,part):
        return sum(f[k].astype('f4') for f in part)/len(part)
    return faces.extract(mean('left',frames[:2]),mean('right',frames[6:]),
                         np.asarray(box['corners']),cam)


@dataclass(frozen=True,repr=False)
class Station(faces.Local):
    corners: np.ndarray
    faces: tuple
    snapshot: object


def save(frames,model,cam,ev):
    points = np.array(model['corners'],float)
    points.flags.writeable = False
    return Station(points, patches(frames,model,cam),
                   three_stop.Snapshot.measure(model,cam,*ev.observed).checked())


def close_loop(visits):
    """Reject the entire transfer if even one direct link contradicts another."""
    need(len(visits)==3 and len({id(v) for v in visits})==3,'missing_stop')
    links = faces.links(visits)
    need(len(links)==3,'missing_print_link')
    groups = list(faces.groups(links))
    need(len(groups)==1 and groups[0][0]==(0,1,2),'permutation_cycle')
    for v,order in zip(visits,groups[0][1]):
        edges = np.linalg.norm(v.corners[[1,2,4]]-v.corners[0],axis=1)[order]
        need(edges[0]>0. and np.isfinite(edges).all(),'bad_axis')
        if v is visits[0]:
            origin = edges
        else:
            need(np.max(abs(np.log(edges/origin))) <= np.log(1.08),'different_print_size')
    return True


def target(seed,cam,prior):
    if seed is None:
        return dict(action='reposition',reason='no_seed',delta_deg=None,tolerance_deg=None)
    result = next_view.propose(np.asarray(seed['corners']),cam,
                               history=[dict(corners=c.copy()) for c in prior])
    need(result['advisory_only'] and not any(result[k] for k in (
        'metric_authorized','measurement_pass','accuracy_verified')), 'planner_authority')
    return {k:result.get(k) for k in ('action','reason','delta_deg','tolerance_deg')}


def check_turn(before,after,cam,wanted):
    need(wanted is not None and wanted['action']=='turn','no_outstanding_turn')
    delta = aimed.delta(before,after,cam)
    need(np.isfinite(delta) and abs(delta-wanted['delta_deg'])<=wanted['tolerance_deg'],
         'turn_missed')
    return float(delta)


class Route(faces.Local):
    """Consume up to three successive still placements, never future exposures."""

    def __init__(self):
        self.clear()
        self._ended = False

    def clear(self):
        self._cam = None
        self._seen = set()
        self._points = []
        self._stations = []
        self._command = None
        self._ended = True

    def _turn(self, proposal, cam, report):
        current = np.asarray(proposal['corners'])
        if self._points:
            report['turned_deg'] = check_turn(self._points[-1],current,cam,self._command)
            for old in self._points:
                need(abs(aimed.delta(old,current,cam))>=10., 'revisited_angle')
        self._points.append(current.copy())

    def _update(self,frames,proposal,local,chart,ev,cam,report):
        try:
            station = save(frames,local,cam,ev)
        except measure.NUMERIC as error:
            self._stations.append(None)
            report['transfer'] = str(error)[:70] or 'no_station'
            return None
        self._stations.append(station)
        if len(self._stations)<3:
            return None
        try:
            need(all(v is not None for v in self._stations),'incomplete_series')
            close_loop(self._stations)
            report['print_cycle'] = True
            a,b,c = self._stations
            pose, shift = three_stop.paired(c.snapshot,a.snapshot,b.snapshot,local,cam)
            report['move_px'] = float(shift)
            model = dict(pose.model(cam),method=proposal['method'])
            revised = assess.confirm(model,frames,cam,ev,chart)
            report['transfer'] = 'verified_current_pixels'
            return revised
        except measure.NUMERIC as error:
            report['transfer'] = str(error)[:70] or 'missing_evidence'
            return None

    def observe(self,frames,camera):
        """A one-use receipt. No link, resume or publication is exposed here."""
        if self._ended:
            raise RuntimeError('closed_route')
        start = perf_counter()
        report = dict(stage=len(self._points)+1, advisory_only=True, metric_authorized=False,
                      accuracy_verified=False, identity_verified=False, print_cycle=False,
                      transfer='not_attempted', observed=False, seed=False)
        local = revised = None
        command = None
        try:
            cam = hd_probe.camera(camera)
            need(self._cam is None or self._cam == cam,'camera_changed')
            self._cam = cam
            chart,meta,ev = assess.evidence(frames,cam)
            keys = signature(frames)
            need(keys.isdisjoint(self._seen),'reused_exposure')
            self._seen.update(keys)
            proposal = assess.nominate(cam,chart,meta,ev,report)
            report['seed'] = True
            self._turn(proposal,cam,report)
            try:
                local = assess.confirm(proposal,frames,cam,ev,chart)
            except measure.NUMERIC as exc:
                self._stations.append(None)
                report['reason'] = str(exc)[:72] or 'refused'
            else:
                report.update(observed=True,reason='observed')
                revised = self._update(frames,proposal,local,chart,ev,cam,report)
            if len(self._points)<3:
                command = target(proposal,cam,self._points[:-1])
                self._command = command.copy()
        except measure.NUMERIC as exc:
            report['reason'] = str(exc)[:72] or 'refused'
        finally:
            if not command or command['action']!='turn':
                self.clear()
        report['total_ms'] = (perf_counter()-start)*1000.
        return dict(local=local, revised=revised, command=command, trace=report)
