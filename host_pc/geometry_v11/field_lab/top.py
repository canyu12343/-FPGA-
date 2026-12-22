"""Single upright face plus observed top. No empty-scene dependency."""
from dataclasses import replace
import itertools
import cv2
import numpy as np
from .. import field_corner, field_edges, field_face as face, field_lid as lid, measure, panels
from ..panels import need
from . import rim


def borders(chart, eyes, line):
    """Keep competitive verticals for independent checks against native depth."""
    radius = max(18., (line.right-line.left)*.18)
    choices = []
    for side, x in zip((-1, 1), (line.left, line.right)):
        a = line.at(x)
        need(a > 0., "invalid_side")
        opts = field_edges.vertical(chart, eyes, None, x, a, radius, a*line.height/chart.B, side)
        need(opts, "no_side")
        choices.append([v for v in opts[:2] if v[1] > .80*opts[0][1]])
    for (l, ls), (r, rs) in itertools.product(*choices):
        if r-l > 48.:
            yield replace(line, left=l, right=r), [float(ls), float(rs)]


def front(chart, cloud, line):
    """Re-estimate slope from the strip centres after resolving the lateral limits."""
    approx = lid.Model(line, chart.h, chart.h-line.height, 0.)
    x, y = lid.observations(chart, cloud, approx)
    p = np.array([line.slope, line.intercept])
    design = np.stack([x, np.ones_like(x)], axis=1)
    for _ in range(5):
        w = 1./(1.+((y-design@p)/.25)**2)
        p = np.linalg.solve((design.T*w)@design, (design.T*w)@y)
    inliers = abs(design@p-y) < .45
    need(inliers.sum() >= 5 and np.ptp(x[inliers]) >= .58*(line.right-line.left),
         "partial_face")
    return replace(line, slope=p[0], intercept=p[1])


def extent(chart, cloud, model):
    """Veto both a wall extrapolated over a gap and a print stripe cutting it short."""
    p = model.plane
    x, y, a = cloud.x, cloud.y, cloud.a
    z = p.at(x)
    unit = (y*chart.B/np.maximum(z, .1)-model.fold)/(model.foot-model.fold)
    measured = (abs(a-z) < .5) & (unit > .15) & (unit < .85)
    bins, counts = np.unique(np.floor((x[measured]-p.left)/6.), return_counts=True)
    centres = (bins[counts >= 8]+.5)*6.
    length = p.right-p.left
    span = min(length*.6, 110.)
    inner = centres[(centres > 0.) & (centres < length)]
    need(len(inner) >= 2, "no_inner_strips")
    margin = max(inner.min(), length-inner.max())/length
    need(margin < .15, "long_unmeasured_span")
    left = int(((centres < -5.) & (centres > -span)).sum())
    right = int(((centres > length+5.) & (centres < length+span)).sum())
    need(6*max(left, right) < max(15., .12*length), "continued_front")
    return dict(empty_end_fraction=float(margin), occupied=len(inner), outside=[left, right])


def proposals(chart, eyes, cloud):
    candidates = []
    for initial in face.planes(chart, cloud):
        try:
            for line, confidence in borders(chart, eyes, initial):
                try:
                    wall = front(chart, cloud, line)
                except measure.NUMERIC:
                    continue
                duplicate = any(abs(w.left-wall.left)+abs(w.right-wall.right)
                                +8.*abs(w.intercept-wall.intercept) < 2. for w in candidates)
                if not duplicate:
                    candidates.append(wall)
                    yield wall, confidence
        except measure.NUMERIC:
            continue


def terminated(chart, eyes, model):
    """The two projected horizontal edges should end at each claimed upright.

    A label can provide a strong vertical inside a face. It cannot explain
    the continuation of both the bottom edge and the fold beyond that line.
    """
    line = model.plane
    sides = []
    for side, start in [(-1., line.left), (1., line.right)]:
        dx = np.r_[np.linspace(-.14, -.02, 39), np.linspace(.05, .34, 39)]
        x = start+side*(line.right-line.left)*dx
        a = line.at(x)
        scores = []
        for lev in (model.foot, model.fold):
            y = a*lev/chart.B
            (p, s, k), (q, t, j) = [field_edges.offsets(chart, im, i, x, y, a)
                                    for i, im in enumerate(eyes)]
            ok = (a > 0.) & (s == t) & k & j & (abs(p-q) < 1.2) & (abs(p+q) < 4.)
            scores.append([float(ok[dx < 0].mean()), float(ok[dx > 0].mean())])
        inside, outside = np.asarray(scores).T
        need(max(inside) > .5, "floating_upright")
        need(min(outside) < .5, "interior_upright")
        sides.append(scores)
    return sides


def roof_patch(chart, observation, box):
    """Test the middle and rear thirds independently of the front edge.

    Include competing *background* Q6 returns, even those excluded from
    the initial elevated cloud. Test each native ray at most once.
    """
    disp, valid = observation
    c = np.asarray(box["corners"])
    quad = c[1]+np.array([[.1, 1./3.], [.9, 1./3.], [.9, .9], [.1, .9]])@(c[[3, 5]]-c[1])
    points = panels.project(quad, chart.cam)
    patch = np.zeros_like(disp, "u1")
    cv2.fillConvexPoly(patch, np.rint(points*32.).astype("i"), 1, shift=5)
    y, x = np.nonzero((patch == 1) & valid)
    normal = chart.n
    distance = normal@c[1]
    need(len(y) >= 12 and abs(distance) > 1., "unobserved_rear_patch")
    rays = panels.rays(np.column_stack([x, y]), chart.cam)
    predicted = chart.F*chart.B*(rays@normal)/distance+chart.cam["d_cx"]
    hits = int((abs(predicted-disp[y, x]/64.) < .9).sum())
    need(hits >= 12 and hits*3 > len(y), "rear_depth_conflict")
    return dict(native=len(y), hits=hits, fraction=hits/len(y))


def hypotheses(chart, eyes, cloud, plane, borders, observation):
    peaks = face.horizontals(chart, eyes, plane)
    h = plane.height
    contacts = [(v, s) for v, s in peaks if abs(v) < .09*h and s > 1.5]
    folds = [(v, s) for v, s in peaks if .75*h < v < 1.32*h and s > 1.5]
    need(folds and contacts, "no_bottom_and_fold")
    # When the shadow edge and contact have comparable contrast, only the
    # contact is expected to lie in the measured support plane.
    strong = [(v, s) for v, s in contacts if s >= .65*contacts[0][1]]
    contact, base = min(strong, key=lambda row: abs(row[0]))
    fold, fold_score = folds[0]
    front_edge = chart.h-fold
    foot = chart.h-contact
    extent(chart, cloud, lid.Model(plane, foot, front_edge, 0.))
    for rear, score in rim.rear_candidates(chart, eyes, plane, front_edge):
        try:
            seed = lid.Model(plane, foot, front_edge, rear)
            candidate, proof = rim.fit(chart, eyes, cloud, seed)
            native = lid.support(chart, cloud, candidate)
            far = lid.overrun(chart, cloud, candidate)
            lateral = extent(chart, cloud, candidate)
            box = candidate.box(chart)
            ends = terminated(chart, eyes, candidate)
            rear_support = roof_patch(chart, observation, box)
        except measure.NUMERIC:
            continue
        evidence = min(proof["line_support"])*np.sqrt(min(base, fold_score, score))
        quality = evidence/(1.+max(proof["line_median_px"])+native["front_median_px"])
        yield box, dict(fit=proof, native=native, extent=far, lateral=lateral,
                        terminations=ends, rear_support=rear_support,
                        score=float(quality), verticals=borders)


def solve(chart, frames, eyes):
    cloud = face.elevated(frames, chart)
    observation = field_corner.observed(frames)
    fits = []
    for plane, signs in proposals(chart, eyes, cloud):
        try:
            fits.extend(hypotheses(chart, eyes, cloud, plane, signs, observation))
        except measure.NUMERIC:
            continue
    return lid.choose(fits)
