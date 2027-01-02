"""Advisory-only profile -> optical contour -> independent original Q6 checks.

This path cannot attest a live camera or an object's identity. A valid
calibration and the uninterrupted capture of one still burst are caller
preconditions. Refusals never return a history item or a synthetic model.
"""
from time import perf_counter
import zlib

import numpy as np

from udp_contest_v9 import DTYPE, reliable
from ... import burst, measure
from ...joint import current, lines
from ...optics import native, support
from ...quality import solid_evidence, visibility
from ...panels import need
from ...v19 import acquire
from ...v20 import hd_probe, hd_evidence
from .. import gravity_profile, contour


def evidence(frames, cam):
    if cam['width'] == 1280:
        hd_evidence.validate(frames)
        ev = hd_evidence.evidence(frames, {})
        chart, meta = hd_evidence.floor(ev, cam)
    else:
        need(isinstance(frames, (tuple, list, np.ndarray)) and len(frames) == 8 and
             all(type(f) is np.ndarray and f.shape == (480,640) and f.dtype == DTYPE and
                 f.flags.c_contiguous and not f.flags.writeable for f in frames),
             'read_only_vga_burst')
        lr = [(f['raw_left'].copy(),f['raw_right'].copy()) for f in frames]
        for side in (0,1):
            need(len({zlib.crc32(pair[side]) for pair in lr})==8, 'repeated_eye')
        motion = float(burst.check(lr))
        need(0. <= motion <= 1., 'moved_surface')
        ev = native.Evidence(frames)
        chart, meta = support.fit(ev, cam, motion)
    return chart,meta,ev


def nominate(cam, chart, meta, ev, trace):
    """Only native Q6/validity, the observed support, and both optical images."""
    t = perf_counter()
    seed = gravity_profile.propose(cam, chart.n, chart.h, meta['sigma_px'], *ev.observed)
    trace['profile_ms'] = 1000.*(perf_counter()-t)
    need(seed.score['min_span_px'] >= 5. and seed.score['q_p75'] < 10., 'unusable_initial')
    t = perf_counter()
    _, pose, audit = contour.estimate(seed.box, cam, chart.n, chart.h,
                                     meta['sigma_px'], ev.eyes, *ev.observed)
    trace['contour_ms'] = 1000.*(perf_counter()-t)
    proposal = contour.inspect(pose, cam, audit).model(cam)
    # Choose one required combination of independent surfaces *before*
    # confirmation. The smaller support has to prove the corresponding face.
    # No alternate family retry on rejection.
    uv = lines.projection(pose.xyz, cam)
    faces = lines.facing(pose.xyz, cam)
    areas = []
    for i, bit in enumerate(lines.BITS):
        a,b = lines.BITS[lines.BITS != bit]
        origin = bit if faces[1,i] else 0
        quad = uv[:, origin+np.array([0,a,a+b,b])]
        xy, yx = quad, np.roll(quad, -1, axis=1)
        size = np.abs((xy[...,0]*yx[...,1]-xy[...,1]*yx[...,0]).sum(1))*.5
        areas.append(float(min(size)) if faces[:,i].any() else 0.)
    need(sorted(areas)[1] > 0., 'only_one_face')
    family = 'top' if areas[0] > min(areas[1:]) else 'walls'
    trace['method'] = family
    return dict(proposal, method=family)


def confirm(model, frames, cam, ev, chart):
    """Same family-specific vetoes as HD, plus the actual last native frame."""
    shape = hd_probe.geometry(model, cam)
    engine = current.Refit(chart, ev.eyes, *ev.observed, model)
    acquire.half_check({}, ev, engine)
    visibility.check(frames, cam, model)
    solid_evidence.check(model, cam, ev.eyes, ev.observed, refit=engine)
    q, conf = frames[-1]['disp_q'], frames[-1]['conf']
    endpoint = hd_probe.check_q6(q, reliable(q, conf), cam, model)
    need(endpoint['ok'], endpoint['reason'])
    return shape


def evaluate(frames, camera):
    """Return separate nomination and confirmed research results, never authority."""
    start = perf_counter()
    trace = dict(accuracy_verified=False, metric_authorized=False, advisory_only=True)
    primary = result = None
    try:
        cam = hd_probe.camera(camera)
        chart, meta, ev = evidence(frames, cam)
        trace['floor_ms'] = 1000.*(perf_counter()-start)
        primary = nominate(cam, chart, meta, ev, trace)
        t = perf_counter()
        try:
            result = confirm(primary, frames, cam, ev, chart)
        finally:
            trace['review_ms'] = 1000.*(perf_counter()-t)
        trace['reason'] = 'observed'
    except measure.NUMERIC as exc:
        trace['reason'] = str(exc)[:72] or 'refused'
    trace['total_ms'] = 1000.*(perf_counter()-start)
    return primary, result, trace
