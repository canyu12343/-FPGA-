"""No-reference V19 probes corresponding to the sealed field and field_lab code.

Only probe acquisition and its local reductions live here. The wall modes,
nonlinear fit, evidence checks, tie-breaking and arbitration stay shared.
"""
from dataclasses import replace
from itertools import product

import numpy as np

from .. import field_edges, field_lid as lid
from ..field_lab import rim
from ..panels import need


def vertical(chart, eyes, guess, a, radius, height):
    """field_edges.vertical with no background and a two-eye column scan."""
    grid = np.arange(-np.ceil(radius)-6., np.ceil(radius)+6.1, .25)+guess
    y = (chart.h*a/chart.B-height*np.linspace(.14, .80, 61))[:, None]
    signs, coverage, median = chart.cold_columns(eyes, grid, y, a, 2.)
    quality = np.minimum(*(np.sqrt(median)*coverage))
    t = grid[4:-4]
    available = (abs(t-guess) <= radius) & (signs[0] == signs[1])
    ok = available & (np.minimum(*coverage) >= .38) & (quality > .35)
    return field_edges.peak_list(quality*available, t, ok, 2., 6)


def borders(chart, eyes, line):
    radius = max(18., (line.right-line.left)*.18)
    choices = []
    for x in (line.left, line.right):
        a = line.at(x)
        need(a > 0., "invalid_side")
        opts = vertical(chart, eyes, x, a, radius, a*line.height/chart.B)
        need(opts, "no_side")
        choices.append([v for v in opts[:2] if v[1] > .80*opts[0][1]])
    for (left, ls), (right, rs) in product(*choices):
        if right-left > 48.:
            yield replace(line, left=left, right=right), [float(ls), float(rs)]


def observations(chart, cloud, model):
    """field_lid.observations with stable buckets on the same eligible pixels."""
    x, y, a = cloud.x, cloud.y, cloud.a
    line = model.plane
    est = line.at(x)
    fraction = (chart.B*y/np.maximum(est, .01)-model.fold)/(model.foot-model.fold)
    good = ((x > line.left+2.5) & (x < line.right-2.5) & (fraction > .1)
            & (fraction < .9) & (abs(est-a) < 1.2))
    x, a = x[good], a[good]
    rows = chart.cold_strips(x, a, np.floor(x/5.).astype(int), 6)
    if rows is None:
        return lid.observations(chart, cloud, model)
    need(len(rows) >= 3, "no_native_front")
    x, a = rows.T
    need(np.ptp(x) > .5*(line.right-line.left), "partial_native_front")
    return x, a


def front(chart, cloud, line):
    approx = lid.Model(line, chart.h, chart.h-line.height, 0.)
    x, y = observations(chart, cloud, approx)
    p = np.array([line.slope, line.intercept])
    design = np.stack([x, np.ones_like(x)], axis=1)
    for _ in range(5):
        w = 1./(1.+((y-design@p)/.25)**2)
        p = np.linalg.solve((design.T*w)@design, (design.T*w)@y)
    inliers = abs(design@p-y) < .45
    need(inliers.sum() >= 5 and np.ptp(x[inliers]) >= .58*(line.right-line.left),
         "partial_face")
    return replace(line, slope=p[0], intercept=p[1])


def horizontals(chart, eyes, plane):
    """field_face.horizontals with fused intensity differences."""
    x = np.linspace(plane.left, plane.right, 96)[9:-9]
    a = plane.at(x)
    need(min(a) > 0., "grazing_wall")
    scale = chart.B/np.mean(a)
    h = plane.height
    steps = np.arange(-.18*h, min(.96*chart.h, 1.9*h), .45*scale)
    need(12 < len(steps) < 4000, "insufficient_wall_height")
    grid = (chart.h-steps[:, None])*a/chart.B
    delta = chart.cold_delta(eyes, x, grid, a, 1.6)
    score = np.maximum.reduce([np.sqrt(np.clip(sign*delta, 0., 35.).min(0)).mean(1)
                               for sign in (-1, 1)])
    return field_edges.peak_list(score, steps, score > .88, 2.1*scale, 15)


def offsets(chart, image, eye, x, y, a):
    t = np.arange(-6., 6.01, .25)
    gaussian = np.exp(-.5*(t[3:-3]/2.8)**2)
    weights, selected, ok = chart.cold_offsets(
        image, eye, x, y, a, t, gaussian, (3.75, 3., .14, 2.35))
    return weights@t[3:-3]/np.maximum(.0001, weights.sum(1)), selected, ok


def trace(chart, eyes, model, level, j, shear):
    back = j == 2
    left, right = model.interval(chart, back)
    need(right-left > 32., "short_horizontal")
    x = np.linspace(left, right, 121)[8:-8]
    y = lid.level_y(chart, model, level, x, j, shear)
    a = model.plane.at(x)*(model.rear/model.fold if back else 1.)
    (p, s, k), (q, t, h) = [offsets(chart, im, i, x, y, a) for i, im in enumerate(eyes)]
    active = (s == t) & k & h & (abs(p-q) < 1.2)
    avg = .5*(p+q)
    valid = rim.common(avg, s, active)
    need(valid.mean() > .45 and np.ptp(x[valid]) > .55*(right-left), "unpaired_horizontal")
    idx = np.flatnonzero(valid)[::3]
    return x[idx], y[idx]+avg[idx], float(valid.mean()), int(active.sum()-valid.sum())


def terminated(chart, eyes, model):
    line = model.plane
    sides = []
    for side, start in [(-1., line.left), (1., line.right)]:
        dx = np.r_[np.linspace(-.14, -.02, 39), np.linspace(.05, .34, 39)]
        x = start+side*(line.right-line.left)*dx
        a = line.at(x)
        scores = []
        for lev in (model.foot, model.fold):
            y = a*lev/chart.B
            (p, s, k), (q, t, j) = [offsets(chart, im, i, x, y, a) for i, im in enumerate(eyes)]
            ok = (a > 0.) & (s == t) & k & j & (abs(p-q) < 1.2) & (abs(p+q) < 4.)
            scores.append([float(ok[dx < 0].mean()), float(ok[dx > 0].mean())])
        inside, outside = np.asarray(scores).T
        need(max(inside) > .5, "floating_upright")
        need(min(outside) < .5, "interior_upright")
        sides.append(scores)
    return sides
