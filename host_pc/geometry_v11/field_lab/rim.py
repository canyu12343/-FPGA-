"""Independent optical witnesses for a front face and its two upper edges."""
from dataclasses import replace
import numpy as np
from scipy.optimize import least_squares
from .. import field_edges as edges, field_lid as lid
from ..panels import need


def rear_candidates(chart, eyes, wall, fold):
    """Scan the rear outline at its own range, endpoints and binocular shift.

    At a candidate ratio r=D/(D+W), project r*endpoint+(1-r)*D*normal.
    This is a homogeneous re-scaling of the translated rear corner. The
    horizontal interval and disparity both change with r, even at zero yaw.
    """
    normal, distance = wall.axes(chart)
    ends = wall.ends(chart)
    scale = chart.B/np.mean(wall.at(np.array([wall.left, wall.right])))
    need(0. < scale and 9. < fold/scale < 1600., "unresolved_lid")
    separation = np.arange(5., .95*fold/scale, .4)
    ratio = 1.-separation*scale/fold
    r = ratio[:, None, None]
    projected = r*ends+(1.-r)*(distance*normal)
    limits = chart.F*projected[:, :, 0]/projected[:, :, 1]
    step = np.diff(limits, axis=1)
    x = limits[:, :1]+np.linspace(.06, .94, 81)*step
    a = ratio[:, None]*wall.at(x)
    y = fold*a/chart.B
    response = []
    for eye, im in enumerate(eyes):
        upper, k = chart.sample(im, x, y-1.5, a, eye)
        lower, j = chart.sample(im, x, y+1.5, a, eye)
        response.append((lower-upper)*(k & j))
    delta = np.asarray(response)
    strength = np.maximum.reduce([np.sqrt(np.clip(sign*delta, 0., 35.).min(0)).mean(1)
                                  for sign in (-1., 1.)])
    support = (strength > 1.5) & (step.ravel() > 32.)
    peaks = edges.peak_list(strength, separation, support, 2., 8)
    return [(float(fold-u*scale), score) for u, score in peaks if u > 6.]


def common(offset, signs, matched):
    """Exclude a separate opposite-sign stripe only if a majority spans the rim.

    A polarity change *on* the same line, e.g. against a patterned floor,
    is consistent with a physical edge and stays in the fit.
    """
    same = matched & signs
    keep = same if 2*same.sum() >= matched.sum() else (matched & ~signs)
    other = matched & ~keep
    if keep.sum() > .65*matched.sum() and other.any():
        gap = abs(np.median(offset[keep])-np.median(offset[other]))
        if gap > 1.:
            return keep
    return matched


def trace(chart, eyes, model, level, j, shear):
    back = j == 2
    left, right = model.interval(chart, back)
    need(right-left > 32., "short_horizontal")
    x = np.linspace(left, right, 121)[8:-8]
    y = lid.level_y(chart, model, level, x, j, shear)
    a = model.plane.at(x)*(model.rear/model.fold if back else 1.)
    (p, s, k), (q, t, h) = [edges.offsets(chart, im, i, x, y, a)
                            for i, im in enumerate(eyes)]
    active = (s == t) & k & h & (abs(p-q) < 1.2)
    avg = .5*(p+q)
    valid = common(avg, s, active)
    need(valid.mean() > .45 and np.ptp(x[valid]) > .55*(right-left), "unpaired_horizontal")
    idx = np.flatnonzero(valid)[::3]
    return (x[idx], y[idx]+avg[idx], float(valid.mean()), int(active.sum()-valid.sum()))


def fit(chart, eyes, cloud, seed):
    """Fit vertical disparity, contact and level ratio with shared top shear."""
    x, depth = lid.observations(chart, cloud, seed)
    line = seed.plane
    initial = np.array([line.at(line.left), line.at(line.right),
                        seed.foot, seed.fold, seed.rear, 0.])
    span = np.array([1.3, 1.3, *([4.5*chart.B/np.mean(initial[:2])]*3),
                     min(10., .04*(seed.foot-seed.fold))])

    def model(z):
        slope = (z[1]-z[0])/(line.right-line.left)
        plane = replace(line, slope=slope, intercept=z[0]-line.left*slope)
        return lid.Model(plane, *z[2:5])

    def offsets(z):
        body = model(z)
        return [lid.level_y(chart, body, z[j+2], row[0], j, z[5])-row[1]
                for j, row in enumerate(observed)]

    def losses(z):
        q = (model(z).plane.at(x)-depth)/.19
        return np.r_[q, np.concatenate(offsets(z))/.7, (z[2]-chart.h)/4.,
                     z[5]/3., (z[:2]-initial[:2])/.55]

    z = initial
    for _ in range(2):
        body = model(z)
        observed = [trace(chart, eyes, body, lev, j, z[5]) for j, lev in enumerate(z[2:5])]
        solved = least_squares(losses, z, bounds=(initial-span, initial+span),
                               loss="soft_l1", max_nfev=55)
        need(solved.success and not solved.active_mask.any(), "unstable_wall")
        z = solved.x
    body = model(z)
    med = float(np.median(abs(body.plane.at(x)-depth)))
    err = [float(np.median(abs(e))) for e in offsets(z)]
    need(med < .4, "weak_wall_fit")
    need(max(err) < 1., "misaligned_horizontals")
    need(abs(chart.h-body.foot) < .04*chart.h, "lost_contact")
    return body, dict(columns=len(x), native_median_px=med, line_median_px=err,
                      line_support=[row[2] for row in observed],
                      stripe_vetoes=[row[3] for row in observed],
                      contact_delta_mm=float(chart.h-body.foot), fold_span_mm=float(z[5]))
