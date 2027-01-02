"""Bounded replay adapter, not a replacement for the live E99 controller.

Exactly one input owner. Only complete, externally verified read-only pairs
may enter. Call lost() on a media timeout even if there is no next packet.
The adapter has no authority to approve a parcel, calibration or shipping.
"""
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from hashlib import sha256

import numpy as np

from udp_contest_v9 import DTYPE
from ... import burst,measure
from ...panels import need
from ...studio import cadence
from ...v20 import hd_probe
from ...v20.registration.faces import Local
from . import search


def reference(a,b):
    return tuple(burst.change(a[k].copy(),b[k].copy()) for k in ('raw_left','raw_right'))


def _accept(f,cam):
    need(type(f) is np.ndarray and f.dtype==DTYPE and f.flags.c_contiguous and
         not f.flags.writeable and f.shape==(cam['height'],cam['width']),
         'invalid_source')
    h,w = f.shape
    brightness = [float(f[k][h//10:9*h//10:4,w//10:9*w//10:4].mean())
                  for k in ('raw_left','raw_right')]
    need(not cadence.weak_eye(*brightness),'poor_signal')
    keys = tuple(sha256(np.ascontiguousarray(f[k])).digest() for k in ('raw_left','raw_right'))
    need(keys[0]!=keys[1],'copied_eye')
    return keys


def _copy(f):
    # _accept checked dtype and packing. Copy all seven bytes per pixel in
    # one pass, including the exact Q6 codes. Never alias an input ring slot.
    g = f.view('u1').copy().view(DTYPE)
    g.setflags(write=False)
    return g


@dataclass(frozen=True)
class Record:
    """Historical preview only. None of these values is an input to search."""
    source: int
    checked: int
    lengths: tuple
    range_mm: float
    volume_cm3: float
    follow: bool


class Desk(Local):
    """Require 8 consecutive inputs plus 3 votes on HD or after motion, else 2.

    The owner can retire a speculative job but cannot enqueue behind one.
    An old answer is never installed on the far side of a discontinuity.
    """
    def __init__(self,cam,*,estimator=search.profile,compare=reference):
        self.cam = hd_probe.camera(cam)
        self._estimator = estimator
        self._compare = compare
        self._pool = ThreadPoolExecutor(max_workers=1,thread_name_prefix='offline_station')
        self._job = self._previous = self._epoch = None
        self._recent = deque(maxlen=40)
        self._book = deque(maxlen=2)
        self._incoming = []
        self._token = 0
        self._motion = False
        self._erase()
        self.discarded = self.committed = self.attempts = 0

    def _erase(self,prior=None):
        self._token += 1
        self._prior = prior
        self._incoming.clear()
        self._ref = self._claim = self._origin = None
        self._count = 0
        self._required = 3 if self.cam['width']==1280 or self._motion else 2

    def _message(self,state,why,model=None):
        # Historic dimensions are deliberately not part of a frame payload.
        action = None
        if state in ('turn_needed','supported') and self._claim and self._claim['cue'] is not None:
            action = self._claim['cue'][1].copy()
        fields = None
        if model is not None:
            fields = dict(dims=tuple(model['dims']),volume_cm3=model['volume_cm3'],
                          rig_range_mm=model['rig_range_mm'],source=self._origin,
                          frame=self._previous,after_turn=self._claim['follow'])
        return dict(state=state,reason=why,serial=self._previous,action=action,current=fields,
                    count=self.committed,stored=len(self._book),fresh=len(self._incoming),
                    votes=self._count,required=self._required,
                    metric_authorized=False,identity_verified=False,
                    accuracy_verified=False,advisory_only=True)

    def records(self):
        return tuple(self._book)

    def lost(self):
        """Explicit timeout or link loss. Never wait for the worker here."""
        self._erase()
        return self._message('withdrawn','no_current_exposure')

    def _reap(self):
        if self._job is None or not self._job.done():
            return
        pending,self._job = self._job,None
        if self._owner_token!=self._token:
            self.discarded += 1
            pending.result()  # Surface an unexpected worker error, never apply it.
            return
        self._claim = pending.result()

    def drain_for_test(self):
        """Offline barrier for deterministic tests. Never updates a frame."""
        if self._job is not None:
            self._job.result(timeout=30.)

    def _consume(self,f,serial):
        if self._ref is not None:
            checks = np.asarray(self._compare(self._ref,f),float)
            need(checks.shape==(2,) and np.isfinite(checks).all() and
                 np.min(checks)>=0.,'bad_motion_score')
            # OpenCV can select a different floating point path for the
            # normalized box filter. Make the original decision near 1.
            if self._compare is not reference and np.min(np.abs(checks-1.))<=1.e-4:
                checks = np.asarray(reference(self._ref,f),float)
            if np.max(checks)>1.:
                cue = self._prior
                if self._claim is not None and (self._count>=self._required or self._claim['model'] is None):
                    cue = self._claim['cue']
                self._motion = True
                self._erase(cue)
                # Treat the first changed sample as untrusted. It may contain
                # a hand. Require eight subsequent stationary inputs.
                return self._message('moving','new_pose')
        self._reap()
        if self._claim is not None:
            claim = self._claim
            if claim['model'] is None:
                if claim['cue'] is None:
                    self._erase()
                    return self._message('reposition',claim['reason'])
                return self._message('turn_needed',claim['reason'])
            q = f['disp_q']
            answer = claim['check'](q,f['conf'])
            if not answer['ok']:
                self._erase()
                return self._message('withdrawn',answer['reason'])
            self._count += 1
            if self._count<self._required:
                return self._message('checking','need_more_exposures')
            model = claim['model']
            if self._count==self._required:
                self._book.append(Record(self._origin,serial,tuple(model['dims']),
                                         model['rig_range_mm'],model['volume_cm3'],
                                         bool(claim['follow'])))
                self.committed += 1
                self._motion = False
            return self._message('supported','observed_now',model)
        if self._job is not None and self._owner_token==self._token:
            return self._message('solving','wait_for_geometry')
        if len(self._incoming)<8:
            self._incoming.append(_copy(f))
            if self._ref is None:
                self._ref = self._incoming[0]
        else:
            # Keep exactly one latest window while a retired worker finishes.
            self._incoming.pop(0)
            self._incoming.append(_copy(f))
            self._ref = self._incoming[0]
        if len(self._incoming)==8 and self._job is None:
            self._owner_token = self._token
            self._ref = self._incoming[-1]
            self._origin = serial
            self._job = self._pool.submit(search.solve,self._estimator,
                                           tuple(self._incoming),self.cam.copy(),self._prior)
            self._incoming.clear()
            self.attempts += 1
            return self._message('solving','wait_for_geometry')
        return self._message('collecting','need_eight')

    def push(self,serial,f,cam,*,epoch):
        """Serial numbers are unwrapped, strictly increasing within a run."""
        if self._pool is None:
            raise RuntimeError('closed')
        try:
            need(type(epoch) is int and epoch>=0 and type(serial) is int and serial>=0,
                 'bad_stamp')
            need(hd_probe.camera(cam)==self.cam,'calibration_changed')
            if self._epoch is None:
                self._epoch = epoch
            need(epoch==self._epoch,'new_session_required')
            if self._previous is not None:
                need(serial>self._previous,'duplicate_or_late')
                if serial!=self._previous+1:
                    self._erase()
            self._previous = serial
            keys = _accept(f,self.cam)
            need(not any(a in p for p in self._recent for a in keys),'repeated_eye')
            self._recent.append(keys)
            return self._consume(f,serial)
        except measure.NUMERIC as exc:
            self._erase()
            return self._message('withdrawn',str(exc)[:60] or 'invalid_input')
        except BaseException:
            self._erase()
            raise

    def close(self):
        self._erase()
        if self._pool:
            self._pool.shutdown(wait=True,cancel_futures=True)
        self._pool = self._job = None
        self._book.clear()
        self._recent.clear()

    def __enter__(self):
        return self

    def __exit__(self,*args):
        self.close()
