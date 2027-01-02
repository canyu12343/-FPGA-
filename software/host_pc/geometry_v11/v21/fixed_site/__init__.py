"""Development-only paired background proposals. No measurement authority."""
from time import perf_counter
from types import SimpleNamespace

from ... import measure
from ...panels import need
from ...v19 import burst_fast, cold_extra, support_cold_fast
from ...v20 import hd_probe
from ...optics import support
from .. import assess
from ..gravity_profile import Support
from ..paired_cold import check_window
from . import alignment, region


def evidence(frames,camera):
    cam = hd_probe.camera(camera)
    if cam['width']==640:
        check_window(frames,{k:cam[k] for k in measure.PARAMS})
        scan = cold_extra.motion(frames)
        need(scan.score<=1., 'moved_surface')
        ev = burst_fast.evidence(frames)
        chart,meta = support.fit(ev, cam, scan.score,numeric=support_cold_fast)
    else:
        chart,meta,ev = assess.evidence(frames, cam)
    s = Support.make(cam, chart.n, chart.h, meta['sigma_px'])
    return cam,chart,meta,ev,s


def context(frames,camera):
    _,_,_,ev,s = evidence(frames,camera)
    return alignment.Context.build(s,ev)


def evaluate(frames,camera,*,pool=None,empty=None):
    """Supply either a separately observed pair or a leave-one-out gallery."""
    start = perf_counter()
    trace = dict(accuracy_verified=False,metric_authorized=False,advisory_only=True)
    primary = final = None
    try:
        need((pool is None) != (empty is None), 'ambiguous_background')
        cam,chart,meta,ev,s = evidence(frames,camera)
        trace['floor_ms'] = 1000.*(perf_counter()-start)
        if pool is not None:
            diff, proof = alignment.select(alignment.Context.build(s,ev),pool)
            trace.update(proof)
        else:
            diff, trace['photometric_error'] = alignment.difference(
                alignment.small(ev.eyes),alignment.small(empty))
        q,valid = ev.observed
        patch = region.locate(s,q,valid,diff)
        trace.update(patch.summary())
        trace['region_ms'] = 1000.*(perf_counter()-start)-trace['floor_ms']
        # Ground witnesses remain in place. No out-of-region raised sample
        # participates in nomination. Final confirmation sees every pixel.
        raised,_ = s.foreground(q,valid)
        search = SimpleNamespace(eyes=ev.eyes, observed=(q,valid & (~raised | patch.mask)))
        primary = assess.nominate(cam,chart,meta,search,trace)
        final = assess.confirm(primary,frames,cam,ev,chart)
        trace['reason'] = 'observed'
    except measure.NUMERIC as exc:
        trace['reason'] = str(exc)[:72] or 'refused'
    trace['total_ms'] = 1000.*(perf_counter()-start)
    return primary,final,trace
