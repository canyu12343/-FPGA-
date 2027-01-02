"""Overlap the three independent ground fits without reusing old geometry.

Advisory simulation. No persistent frame pool, no upgrade to a real decision.
The two helpers only read the shared evidence. The calling solver fits the
full window while the helpers fit opposite halves; failures join in slot
order. Preload verified DLLs on the caller, never compile on reception.
"""
from concurrent.futures import ThreadPoolExecutor, wait
from time import perf_counter
import zlib

import numpy as np

from udp_contest_v9 import DTYPE
from ... import measure, panels
from ...optics import native
from ...panels import need
from ...v19 import burst_fast
from ...v20 import hd_probe, hd_evidence
from .. import assess, floor_kernel, still_kernel
from ..quick_cold import ground
from ..turn_desk import reference, search


def validate(frames,cam):
    """Check CRC diversity and motion against the actual final observation."""
    h,w = cam['height'],cam['width']
    key = 'read_only_hd_burst' if w==1280 else 'read_only_vga_burst'
    need(isinstance(frames,(tuple,list,np.ndarray)) and len(frames)==8 and
         all(type(f) is np.ndarray and f.shape==(h,w) and f.dtype==DTYPE
             and f.flags.c_contiguous and not f.flags.writeable for f in frames),key)
    for eye in ('raw_left','raw_right'):
        need(len({zlib.crc32(np.ascontiguousarray(f[eye])) for f in frames})==8,
             'repeated_eye')
    motion = 0.
    for f in frames[:-1]:
        a,b = still_kernel.compare(f,frames[-1])
        if min(abs(a-1.),abs(b-1.))<=1.e-4:
            a,b = reference(f,frames[-1])
        need(np.isfinite([a,b]).all() and min(a,b)>=0. and max(a,b)<=1.,'moved_surface')
        motion = max(motion,a,b)
    return motion


def _chart(plane,meta,others,cam,motion):
    if cam['width']==640:
        info = ground.agree(plane,meta,others,cam,motion)
        cls = native.Chart
    else:
        h,w = hd_probe.HD
        rays = panels.rays(np.array([[x,y] for x in (0.,w-1.) for y in (h/2.,h-1.)]),cam)
        spread = [float(np.max(abs(rays@(p-plane)))) for p in others]
        need(len(spread)==2 and np.isfinite(spread).all() and
             max(spread)<=max(.5,3.*meta['sigma_px']),'inconsistent_floor')
        info = dict(meta,split_error_px=spread)
        cls = hd_evidence.Chart
    return cls((info['normal'],info['height_mm']),cam),info


class Session:
    """One owner and at most two helpers. Do not call concurrently."""
    def __init__(self):
        need(native.connect() and burst_fast.connect() is not None,'native_unavailable')
        self._score = floor_kernel.prepare()
        self._pool = ThreadPoolExecutor(max_workers=2,thread_name_prefix='split_floor')

    def _slot(self,ev,idx,cam):
        if cam['width']==640:
            return ground.fit_slot(ev,idx,cam,self._score)
        return hd_evidence._plane(ev,idx,cam)

    def evidence(self,frames,camera,trace=None):
        if self._pool is None:
            raise RuntimeError('closed')
        t0 = perf_counter()
        cam = hd_probe.camera(camera)
        motion = validate(frames,cam)
        t1 = perf_counter()
        ev = (burst_fast.evidence(frames) if cam['width']==640
              else hd_evidence.evidence(frames,{}))
        t2 = perf_counter()
        halves = []
        try:
            for i in (1,2):
                halves.append(self._pool.submit(self._slot,ev,i,cam))
            p,meta = self._slot(ev,0,cam)
            others = [result.result()[0] for result in halves]
            chart,audit = _chart(p,meta,others,cam,motion)
        finally:
            if halves:
                wait(halves)
                # Never hide a backend failure under an expected geometric veto.
                for job in halves:
                    problem = job.exception()
                    if problem and not isinstance(problem,measure.NUMERIC):
                        raise problem
        if trace is not None:
            trace.update(motion_ms=1000.*(t1-t0),fusion_ms=1000.*(t2-t1),
                         floor_ms=1000.*(perf_counter()-t2))
        return chart,audit,ev

    def solve(self,frames,cam,trace=None):
        cost = {} if trace is None else trace
        chart,meta,ev = self.evidence(frames,cam,cost)
        seed = assess.nominate(cam,chart,meta,ev,cost)
        begin = perf_counter()
        try:
            model = assess.confirm(seed,frames,cam,ev,chart)
            return search.Proposal(seed,model,'observed')
        except measure.NUMERIC as exc:
            return search.Proposal(seed,None,str(exc)[:68] or 'unobserved')
        finally:
            cost['confirm_ms'] = 1000.*(perf_counter()-begin)

    def close(self):
        if self._pool is not None:
            self._pool.shutdown(wait=True,cancel_futures=True)
            self._pool = None

    def __enter__(self):
        return self

    def __exit__(self,*args):
        self.close()
