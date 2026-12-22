"""Project the same upright edge into both eyes, then fit the two wall lengths."""
import numpy as np
import cv2
from scipy.optimize import least_squares
from . import field_corner as wall
from .panels import need


def peak_list(values, position, support, radius, count):
    """Subpixel locations from the joint gradient profile, not from the integer maximum."""
    step = float(position[1]-position[0])
    size = max(1, int(round(radius/step)))
    maxima = cv2.dilate(values.astype("f")[:, None], np.ones((2*size+1, 1), "u1"))[:, 0]
    indices = np.flatnonzero(support & (values > 0.) & (values >= maxima-1.e-6))
    chosen = []
    for k in indices[np.argsort(-values[indices])]:
        if k < size or k+size >= len(values) or any(abs(position[k]-q[0]) < radius*2 for q in chosen):
            continue
        sl = slice(k-size, k+size+1)
        weights = np.maximum(values[sl]-.12*values[k], 0.)**2
        center = float(position[sl]@weights/weights.sum())
        chosen.append((center, float(values[k])))
        if len(chosen) == count:
            break
    return chosen


def vertical(chart, eyes, lights, guess, a, radius, height, side):
    """Find matched left, folding or right verticals in order -1, 0, 1."""
    grid = np.arange(-np.ceil(radius)-6., np.ceil(radius)+6.1, .25)+guess
    x = grid[None, :]
    y = (chart.h*a/chart.B-height*np.linspace(.14, .80, 61))[:, None]
    scores, signs, coverage = [], [], []
    for eye, im in enumerate(eyes):
        value, valid = chart.sample(im, x, y, a, eye)
        diff = value[:, 4:]-value[:, :-4]
        # Average over two pixels to keep the sign of a softly focused fold.
        change = value[:, 8:]-value[:, :-8]
        polarity = np.sign(np.median(change, 0))
        consistent = np.mean((change*polarity > 2.) & valid[:, 4:-4], 0)
        energy = np.maximum(0., diff[:, 2:-2]*polarity)
        response = np.sqrt(np.median(energy, 0))*consistent
        if lights is not None:
            before, _ = chart.sample(lights[eye][0], x, y, a, eye)
            active = np.minimum(1., abs(before-value)/max(10., 5*lights[eye][3])).mean(0)
            left = np.mean([np.roll(active, j)[4:-4] for j in range(10, 21, 2)], 0)
            right = np.mean([np.roll(active, -j)[4:-4] for j in range(10, 21, 2)], 0)
            if side:
                response *= np.clip(.12+side*(left-right), 0., 1.)
            else:
                response *= np.minimum(left, right)
        scores.append(response)
        signs.append(polarity)
        coverage.append(consistent)
    t = grid[4:-4]
    available = (abs(t-guess) <= radius) & (signs[0] == signs[1])
    quality = np.minimum(*scores)
    ok = available & (np.minimum(*coverage) >= .38) & (quality > .35)
    return peak_list(quality*available, t, ok, 2., 6)


def borders(chart, cloud, initial, height, eyes, lights):
    lo, hi = np.percentile(cloud.x, [.5, 99.5])
    size = hi-lo
    need(size > 22., "unresolved_body")
    estimates = []
    for side, x in zip((-1, 0, 1), (lo, initial.middle, hi)):
        a = float(initial.at(x, chart.F))
        need(a > .6*initial.peak, "unreliable_extent")
        span = max(10., .11*size) if side else max(14., .2*size)
        options = vertical(chart, eyes, lights, x, a, span, height*a/initial.peak, side)
        need(options, "no_common_vertical")
        estimates.append(options)
    return estimates


def roof(chart, eyes, lights, points, estimated):
    """Seek the complete upper silhouette, including the invisible fourth upright."""
    far = points[0]+points[2]-points[1]
    back = np.stack((points[0], far, points[2]))
    u = chart.F*back[:, 0]/back[:, 1]
    need(np.all(np.diff(u) > 0.), "unresolved_roof")
    x = np.linspace(u[0], u[-1], 95)[6:-6]
    a = np.interp(x, u, chart.F*chart.B/back[:, 1])
    scale = np.median(back[:, 1])/chart.F
    step = np.arange(-.28*estimated/scale, .31*estimated/scale, .5)
    heights = estimated+step*scale
    need(len(heights) >= 9, "short_roof")
    y = (chart.h-heights[:, None])/chart.B*a
    levels = []
    for eye, im in enumerate(eyes):
        values = []
        for dy in (-5., -1.5, 1.5, 5.):
            v, valid = chart.sample(im, x, y+dy, a, eye)
            if lights is not None:
                old, _ = chart.sample(lights[eye][0], x, y+dy, a, eye)
                diff = np.minimum(1., abs(old-v)/max(8., 4*lights[eye][3]))
            else:
                diff = np.zeros_like(v)
            values.append((v, diff, valid))
        delta = values[2][0]-values[1][0]
        active = np.logical_and.reduce([z[2] for z in values])
        strength = np.minimum(abs(delta)/25., 1.)*active
        if lights is not None:
            low, high, near, inner = (z[1] for z in values)
            gate = np.maximum(0., (inner+near-low-high)*.5)
            strength *= .25+.75*gate
        levels.append((strength, delta))
    score = np.minimum(levels[0][0], levels[1][0])
    score *= levels[0][1]*levels[1][1] > 0.
    response = score.mean(1)
    peaks = peak_list(response, step, (response > .20) & (heights < chart.h), 2., 3)
    need(peaks, "no_top_transition")
    need(len(peaks) == 1 or peaks[1][1] < .85*peaks[0][1], "ambiguous_top_transition")
    return float(estimated+peaks[0][0]*scale), peaks[0][1]


def offsets(chart, image, eye, x, y, a):
    """Return signed offsets of vertical scans through top or contact boundaries."""
    t = np.arange(-6., 6.01, .25)
    values, valid = chart.sample(image, x[:, None], y[:, None]+t, a[:, None], eye)
    diff = values[:, 6:]-values[:, :-6]
    t = t[3:-3]
    out = []
    for sign in (-1., 1.):
        energy = np.maximum(0., diff*sign)*np.exp(-.5*(t/2.8)**2)
        k = np.argmax(energy, 1)
        strength = energy[np.arange(len(x)), k]
        peak = t[k]
        ok = valid.all(1) & (abs(peak) < 3.75) & (strength > 3.)
        weight = (np.maximum(0., diff*sign-.14*strength[:, None])**2
                  * (abs(t-peak[:, None]) < 2.35))
        location = weight@t/np.maximum(.0001, weight.sum(1))
        out.append((np.where(ok, strength, 0.), location))
    selected = out[1][0] > out[0][0]
    return (np.where(selected, out[1][1], out[0][1]), selected,
            (out[0][0]+out[1][0]) > 0.)


def joint_observations(chart, eyes, profile, height, top):
    """Only accept an edge with consistent sign and localization in both eyes."""
    points = profile.position(chart.F, chart.B)
    if top:
        points[1] = points[0]+points[2]-points[1]
    knots = chart.F*points[:, 0]/points[:, 1]
    need(np.all(np.diff(knots) > 0.), "invalid_silhouette")
    x = np.arange(np.ceil(knots[0]+3), knots[-1]-3., .6)
    a = np.interp(x, knots, chart.F*chart.B/points[:, 1])
    y = (chart.h-(height if top else 0.))*a/chart.B
    l, r = [offsets(chart, im, i, x, y, a) for i, im in enumerate(eyes)]
    ok = l[2] & r[2] & (l[1] == r[1]) & (abs(l[0]-r[0]) < 1.2)
    # Do not let one long flat run dominate the entire fit.
    need(ok.size and ok.mean() > .25 and np.ptp(x[ok]) > .45*np.ptp(knots),
         "unsupported_top" if top else "unsupported_contact")
    ids = np.flatnonzero(ok)[::4]
    need(len(ids) >= 8, "too_few_boundary_samples")
    return x[ids], y[ids]+.5*(l[0][ids]+r[0][ids])


def refine(chart, eyes, columns, profile, height):
    """Jointly fit native disparity and two independently projected silhouettes.

    The ground coordinate may have a small constant image error. Its only
    role is a nuisance offset shared between top and bottom residuals.
    Changes to the measured ground plane and disparity raster are forbidden.
    """
    x, depth, spread = columns
    keep = (x > profile.left+2.) & (x < profile.right-2.)
    x, depth, spread = x[keep], depth[keep], spread[keep]
    foot_x, foot_y = joint_observations(chart, eyes, profile, height, False)
    roof_x, roof_y = joint_observations(chart, eyes, profile, height, True)
    initial = np.array([profile.middle, profile.peak, profile.angle, height, 0.])
    f = chart.F
    sigma = np.hypot(.09, .45*spread)

    def parameters(t):
        return wall.Profile(profile.left, t[0], profile.right, t[1], t[2])

    def losses(t):
        shape = parameters(t)
        xyz = shape.position(f, chart.B)
        xyz[1] = xyz[0]+xyz[2]-xyz[1]
        knots = f*xyz[:, 0]/xyz[:, 1]
        need(np.all(np.diff(knots) > 0.), "grazing_back")
        upper = np.interp(roof_x, knots, (chart.h-t[3])*f/xyz[:, 1])
        lower = shape.at(foot_x, f)*chart.h/chart.B
        return np.r_[(shape.at(x, f)-depth)/sigma, (lower+t[4]-foot_y)/.63,
                     (upper+t[4]-roof_y)/.9, t[0]-profile.middle, t[4]/.6]

    span = np.array([4., .25, .20, min(30., height*.25), 1.5])
    lo, hi = initial-span, initial+span
    lo[2] = max(lo[2], .04-np.arctan2(profile.left, f))
    hi[2] = min(hi[2], 1.53-np.arctan2(profile.right, f))
    hi[3] = min(hi[3], chart.h)
    need(np.all(initial > lo) and np.all(initial < hi), "weak_initial_corner")
    solved = least_squares(losses, initial, loss="soft_l1", bounds=(lo, hi), max_nfev=60)
    need(solved.success and not np.any(solved.active_mask), "unstable_corner")
    out = parameters(solved.x)
    new_height = float(solved.x[3])
    err = solved.fun
    foot = err[len(x):len(x)+len(foot_x)]*.63
    roof = err[len(x)+len(foot_x):-2]*.9
    need(max(np.median(abs(foot)), np.median(abs(roof))) < 1., "weak_boundary_agreement")
    need(np.median(abs(out.at(x, f)-depth)) < .25, "native_depth_conflict")
    return out, new_height, dict(foot_points=len(foot), roof_points=len(roof),
        foot_median_px=float(np.median(abs(foot))), roof_median_px=float(np.median(abs(roof))),
        nuisance_px=float(solved.x[4]), native_median_px=float(np.median(abs(out.at(x, f)-depth))))
