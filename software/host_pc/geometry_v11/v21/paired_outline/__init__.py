"""Non-publishing two-stop experiment, retaining at most one previous burst.

Standalone data never authenticate a parcel. Explicit continuity is required
even in a synthetic experiment. A lost current view never returns a past model.
"""
from copy import deepcopy
from dataclasses import dataclass
from hashlib import sha256
from time import perf_counter

from ... import measure
from ...panels import need
from ...v20 import hd_probe
from ...v20.registration.faces import Local
from .. import assess, guided
from .fit import View, fit


def _digest(frames):
    return tuple(sha256(memoryview(f).cast('B')).digest() for f in frames)


@dataclass(repr=False)
class Capture(Local):
    frames: tuple
    signature: frozenset
    source: tuple
    chart: object
    meta: dict
    ev: object
    proposal: dict
    model: object
    reason: str

    @classmethod
    def read(cls,frames,cam):
        chart,meta,ev = assess.evidence(frames,cam)
        keys = guided.signature(frames)
        proposal = assess.nominate(cam,chart,meta,ev,{})
        try:
            model = assess.confirm(proposal,frames,cam,ev,chart)
            reason = 'observed'
        except measure.NUMERIC as exc:
            model,reason = None,str(exc)[:64] or 'unverified'
        return cls(tuple(frames),keys,_digest(frames),chart,meta,ev,proposal,model,reason)

    def intact(self):
        need(all(not f.flags.writeable for f in self.frames) and _digest(self.frames)==self.source,
             'changed_input')

    def readout(self,cam):
        need(self.model is not None,'unverified_station')
        return View.read(self.model,cam,self.chart,self.meta['sigma_px'],self.ev)

    def veto(self,pose,cam):
        candidate = dict(pose.model(cam),method=self.proposal['method'])
        return assess.confirm(candidate,self.frames,cam,self.ev,self.chart)


class Sequence(Local):
    """Two calls at most. The camera, captures and command remain private."""

    def __init__(self):
        self._old = self._command = self._camera = None
        self._closed = False

    def close(self):
        self._old = self._command = self._camera = None
        self._closed = True

    def _pair(self,new,cam,continuous,report):
        old = self._old
        need(old.signature.isdisjoint(new.signature),'reused_exposure')
        report['turn_seen'] = guided.check_turn(old.proposal['corners'],new.proposal['corners'],
                                                cam,self._command)
        local = new.model
        result = dict(local=local,joint=local,pivot=local)
        report['reason'] = new.reason
        try:
            need(continuous is True,'no_continuity')
            old.intact()
            new.intact()
            one,two = old.readout(cam),new.readout(cam)
        except measure.NUMERIC as exc:
            report.update(joint=str(exc)[:64],pivot=str(exc)[:64])
            return result
        for branch in ('joint','pivot'):
            t = perf_counter()
            try:
                (a,b),stats = fit(one,two,pivot=branch=='pivot')
                # The two checks use separate original stereo evidence,
                # never a plane or a synthesized exposure from the other stop.
                old.veto(a,cam)
                revised = new.veto(b,cam)
                guided.check_turn(a.xyz,b.xyz,cam,self._command)
                report[branch] = 'used'
                report[branch+'_movement'] = [stats[k]['total'] for k in ('first','last')]
                result[branch] = revised
            except measure.NUMERIC as exc:
                report[branch] = str(exc)[:64] or 'unverified'
            report[branch+'_ms'] = 1000.*(perf_counter()-t)
        old.intact()
        new.intact()
        return result

    def advance(self,frames,camera,*,continuous=False):
        if self._closed:
            raise RuntimeError('end_of_series')
        start = perf_counter()
        report = dict(stage=1 if self._old is None else 2,advisory_only=True,
                      metric_authorized=False,identity_verified=False,accuracy_verified=False,
                      joint='not_attempted',pivot='not_attempted')
        result = dict(local=None,joint=None,pivot=None)
        command = None
        finish = True
        try:
            cam = hd_probe.camera(camera)
            need(self._camera is None or self._camera==cam,'camera_changed')
            now = Capture.read(frames,cam)
            if self._old is None:
                report['reason'] = now.reason
                result = dict.fromkeys(result,now.model)
                command = guided.target(now.proposal,cam,[])
                if command['action']=='turn':
                    self._command = command.copy()
                    self._camera = cam
                    self._old = now
                    finish = False
            else:
                result = self._pair(now,cam,continuous,report)
        except measure.NUMERIC as exc:
            report['reason'] = str(exc)[:64] or 'refused'
            result = dict.fromkeys(result)
        finally:
            if finish:
                self.close()
        report['ms'] = 1000.*(perf_counter()-start)
        return dict(command=command,trace=report,**{k:deepcopy(v) for k,v in result.items()})
