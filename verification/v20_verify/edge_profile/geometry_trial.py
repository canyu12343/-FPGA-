"""A profile-only change to the two weak spans of a partial reconstruction.

No lookup keys, class, exposure names, measured ranges or reference sizes.
An independently registered front frame sets the axes. Enrollment flags,
support selection and the current query's hidden side stay out of each
leave-one-out peak search. No track or challenge may recenter a peak.
"""
import numpy as np
import landmark
import curve_peak as cp
from geometry_v11 import measure
from geometry_v11.joint import lines
from geometry_v11.panels import need
from geometry_v11.quality import visibility, solid_evidence
from geometry_v11.v20 import hd_probe, partial, partial_fit as fit, partial_match as match


def prepare(anchor, frames):
    """One compact set of curves per enrolled canonical face in this visit."""
    images = cp.halves(frames)
    return {id(view): cp.capture(view, images) for _, view in anchor.views}


def _registered(frames, camera, gallery, original, trace):
    keys, ev, chart = partial._observe(frames, camera)
    images = match.eyes(frames)
    choices = partial._matches(gallery, keys, chart, ev, images, {})
    chosen = [c for c in choices if c[0] in trace['support']]
    directions = [k for k, v in trace['directions'].items() if v == 'ok']
    if len(directions) != 1 or [c[0] for c in chosen] != trace['support']:
        raise RuntimeError('changed_registration')
    seed = dict(partial._directions(choices[0][1].points, chart.cam))[directions[0]]
    query = fit.observe(chart, ev, seed, query=True)
    views = [query]+[v for _, _, _, v in chosen]
    initial, _ = fit.solve(views)
    if not np.allclose(initial[0], original['corners'], rtol=0., atol=.001):
        raise RuntimeError('changed_front_bundle')
    uv = lines.projection(seed[[1, 3, 2, 0]], chart.cam)
    pair = tuple(match._field(img, quad, np.array([0, 0]))
                 for img, quad in zip(images, uv, strict=True))
    marks = [pair]+[m.fields for _, _, m, _ in chosen]
    return ev, images, views, marks, initial


def _peaks(views, cache, audit):
    peaks = {}
    # Keep both diagnostics even if the first coordinate is unobservable.
    for name in cp.NAMES:
        item = audit[name] = dict(stage='sampling')
        try:
            curves = [cache[id(view)][name] for view in views[1:]]
            for c in curves:
                if isinstance(c, str):
                    raise ValueError(c)
            peaks[name] = cp.common(curves, item)
            item['reason'] = 'ok'
        except ValueError as exc:
            item['reason'] = str(exc)[:72]
    need(len(peaks) == 2, 'unconfirmed_profile')
    return peaks


def _placement(initial, peaks):
    # Common span parallel to the front, local bottom centres and rotations
    # are fixed to the front_bundle control. No new pose minimization.
    poses = [(p[[0, 2]].mean(0), lines.basis(p)[0]) for p in initial]
    sides = lines.basis(initial[0])[1].copy()
    sides[0], sides[2] = peaks['height'], peaks['depth']
    points = [o+(fit.COEFF*sides)@axes for o, axes in poses]
    return sides, poses, points


def _alignment(view, points, peaks):
    """The independent enrollment scan must still explain the *final* line."""
    cam = view.chart.cam
    enrolled = view.origin+(fit.COEFF*view.init)@view.axes
    deviation = 0.
    for name in cp.NAMES:
        nominal = cp._project(view, name, [peaks[name]])[:, 0]
        need(cp.edge(enrolled, cam, name) == cp.edge(points, cam, name), 'changed_rear_side')
        ids = list(cp.edge(points, cam, name))
        observed = lines.projection(points[ids], cam)
        normal = cp._normal(observed)
        error = np.abs(np.sum((nominal-observed)*normal[:, None], axis=2))
        deviation = max(deviation, float(error.max()))
    need(deviation <= cp.LIMIT_PX, 'registered_line_shift')
    return deviation


def _geometry(views, initial, peaks, audit):
    sides, poses, points = _placement(initial, peaks)
    alternate, _ = fit.solve(views, perturb=1.04)
    other, _, _ = _placement(alternate, peaks)
    sensitivity = float(np.max(abs(sides/other-1.)))
    need(sensitivity <= .002, 'initial_depth_dependence')
    h, _, terms, _ = fit._normal(views, poses, sides)
    contribution = np.array([a[2, 2] for _, a in terms])/h[2, 2]
    sigma = np.sqrt(np.diag(np.linalg.inv(h)))/sides
    need(np.all((sigma > 0.) & (sigma < .08)) and contribution[0] == 0.
         and (contribution >= 0.).all() and (contribution[1:] > .02).sum() >= 2,
         'weak_geometry')
    shift, distance = 0., 0.
    checks = []
    for view, before, after in zip(views, initial, points, strict=True):
        cam = view.chart.cam
        need(np.array_equal(lines.facing(before, cam), lines.facing(after, cam)),
             'changed_face')
        error = lines.projection(after, cam)-lines.projection(before, cam)
        shift = max(shift, float(np.linalg.norm(error, axis=2).max()))
        need(shift <= 3., 'outside_rim_update')
        checks.append(fit.check(view, after))
        if not view.query:
            distance = max(distance, _alignment(view, after, peaks))
    audit.update(sensitivity=sensitivity, shift_px=shift, line_px=distance,
                 contributions=contribution.tolist(), relative_sigma=sigma.tolist(),
                 views=[detail for _, detail in checks])
    return points, checks[0][0]


def _prints(views, marks, images, points, audit):
    # Reuse the reciprocal print tracks purely as a veto. Direct bilateral
    # links only: paths through another support cannot certify the query.
    links = landmark.connect(views, marks)
    counts = {(c.j, c.eye): len(c.first) for c in links if c.i == 0}
    least = min(counts.get((j, eye), 0) for j in range(1, len(views)) for eye in (0, 1))
    need(least >= 8, 'missing_direct_track')
    cam = views[0].chart.cam
    uv = lines.projection(points[0][[1, 3, 2, 0]], cam)
    fields = [match._field(img, quad, np.array([0, 0]))[match.INNER]
              for img, quad in zip(images, uv, strict=True)]
    quality = min(match.ncc(out, mark[match.INNER]) for pair in marks[1:]
                  for out, mark in zip(fields, pair, strict=True))
    need(quality > .55, 'unconfirmed_final_print')
    audit.update(min_direct_tracks=least, texture=quality)


def propose(frames, camera, gallery, cache, original, trace):
    """Only for a previously verified full-front association; never authorize."""
    audit = dict(publishable=False, identity_confirmed=False, accuracy_verified=False,
                 stage='registration')
    try:
        need(original is not None and trace['reason'] == 'ok' and
             trace['publishable'] is trace['identity_confirmed'] is False, 'missing_control')
        ev, images, views, marks, initial = _registered(frames, camera, gallery, original, trace)
        audit['stage'] = 'profiles'
        peaks = _peaks(views, cache, audit)
        audit['stage'] = 'geometry'
        points, model = _geometry(views, initial, peaks, audit)
        cam = views[0].chart.cam
        audit['stage'] = 'print'
        _prints(views, marks, images, points, audit)
        audit['stage'] = 'query_rim'
        pair = cp.halves(frames)
        rims = []
        for eyes in (ev.eyes, pair[:2], pair[2:]):
            rim = partial._held_rim(tuple(np.rint(im).astype('u1') for im in eyes), points[0], cam)
            need(rim['edge'] == trace['held_rim']['edge'], 'changed_rim')
            rims.append(rim)
        audit['stage'] = 'native'
        hd_probe.geometry(model, cam)
        visibility.check(frames, cam, model)
        solid_evidence.outside(model, cam, ev.observed)
        audit.update(stage='confirmed', rims=rims, reason='ok')
        return model, audit
    except measure.NUMERIC as exc:
        audit['reason'] = str(exc)[:72] or 'no_evidence'
        return None, audit
