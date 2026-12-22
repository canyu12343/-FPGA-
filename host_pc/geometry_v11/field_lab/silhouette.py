"""Trace the visible upper contour on either side of camera height."""
import numpy as np
import cv2
from .. import field_edges as edges
from ..panels import need


def depth(chart, profile, x, rear):
    """The outer top outline is the rear pair only when looking down on it."""
    points = profile.position(chart.F, chart.B)
    if rear:
        points[1] = points[0]+points[2]-points[1]
    vertices = chart.F*points[:, 0]/points[:, 1]
    need(np.all(np.diff(vertices) > 0.), "invalid_upper_profile")
    return np.interp(x, vertices, chart.F*chart.B/points[:, 1])


def upper(chart, eyes, lights, profile, guess):
    """Search in metric height. Select front or rear disparity per hypothesis."""
    x = np.linspace(profile.left, profile.right, 95)[6:-6]
    front = depth(chart, profile, x, False)
    rear = depth(chart, profile, x, True)
    step = np.median(profile.position(chart.F, chart.B)[:, 1])/chart.F
    need(step > 0. and 8. < guess/step < 1600., "invalid_height_search")
    offsets = np.arange(-.30*guess/step, .36*guess/step, .5)
    heights = guess+offsets*step
    a = np.where(heights[:, None] < chart.h, rear, front)
    y = (chart.h-heights[:, None])*a/chart.B
    response = []
    for eye, image in enumerate(eyes):
        samples = []
        back, _, _, noise = lights[eye]
        for offset in (-5., -1.5, 1.5, 5.):
            v, valid = chart.sample(image, x, y+offset, a, eye)
            before, _ = chart.sample(back, x, y+offset, a, eye)
            change = np.minimum(1., abs(v-before)/max(8., 4*noise))
            samples.append((v, change, valid))
        grad = samples[2][0]-samples[1][0]
        inside = np.logical_and.reduce([v[2] for v in samples])
        low, high, near, inner = [v[1] for v in samples]
        gate = np.maximum(0., .5*(inner+near-low-high))
        response.append((np.minimum(abs(grad)/25., 1.)*inside*(.25+.75*gate), grad))
    score = np.minimum(response[0][0], response[1][0])
    score *= response[0][1]*response[1][1] > 0.
    mean = score.mean(1)
    peaks = edges.peak_list(mean, offsets, mean > .20, 2., 4)
    need(peaks, "no_common_top")
    need(len(peaks) < 2 or peaks[1][1] < .85*peaks[0][1], "ambiguous_top")
    return float(guess+peaks[0][0]*step), float(peaks[0][1])


def horizontal_limits(chart, eyes, lights, profile, height):
    """Locate the longest supported upper boundary extending through the body.

    A wall next to the carton can create its own vertical. Require evidence
    for the same top edge near the candidate extent before searching a side.
    """
    span = profile.right-profile.left
    x = np.arange(np.floor(profile.left-.30*span-4.), np.ceil(profile.right+.30*span+4.), .5)
    a = depth(chart, profile, x, height < chart.h)
    y = (chart.h-height)*a/chart.B
    gradients, scores = [], []
    t = np.arange(-6., 6.1, .5)
    for eye, image in enumerate(eyes):
        args = x[:, None], y[:, None]+t, a[:, None], eye
        v, active = chart.sample(image, *args)
        past, _ = chart.sample(lights[eye][0], *args)
        gradients.append((v[:, 7:]-v[:, :-7])*active.all(1)[:, None])
        contrast = np.median(abs(v-past)[:, -6:], axis=1)
        scores.append(np.sqrt(np.minimum(1., contrast/18.)))
    left, right = gradients
    signal = np.where(left*right > 0., np.minimum(abs(left), abs(right)), 0.)
    heat = np.max(np.minimum(signal/38., 1.)*np.exp(-.5*((t[4:-3]-.25)/2.8)**2), axis=1)
    heat *= np.minimum(*scores)
    response = cv2.GaussianBlur(heat[None], (13, 1), 1.9)[0]
    # Maximize evidence over a contiguous interval that straddles the middle.
    seq = np.r_[0., np.cumsum(response-.28)]
    center = len(x)//2
    lo = int(np.argmin(seq[:center]))
    hi = int(center+np.argmax(seq[center:]))
    need(hi-lo > 48 and lo > 0 and hi < len(x) and
         response[lo:hi].mean() > .5, "weak_top_extent")
    return float(x[lo]), float(x[hi-1])


def upper_vertical(chart, eyes, profile, height, x0, radius=14.):
    """An upper segment is less vulnerable than the base to cast shadows."""
    grid = np.arange(-radius-6., radius+6.1, .25)+x0
    a = profile.at(np.clip(x0, profile.left, profile.right), chart.F)
    y = ((chart.h-height+height*np.linspace(.05, .8, 64))*a/chart.B)[:, None]
    scores, signs = [], []
    for eye, image in enumerate(eyes):
        value, valid = chart.sample(image, grid[None, :], y, a, eye)
        broad = value[:, 8:]-value[:, :-8]
        local = value[:, 6:-2]-value[:, 2:-6]
        polarity = np.sign(np.median(broad[:28], axis=0))
        sustained = (broad*polarity > 2.) & valid[:, 4:-4]
        energy = np.maximum(0., local*polarity)
        score = (np.sqrt(np.median(energy[:26], axis=0))*sustained[:26].mean(0)
                 * np.sqrt(.1+sustained.mean(0)))
        scores.append(score)
        signs.append(polarity)
    t = grid[4:-4]
    same = (abs(t-x0) <= radius) & (signs[0] == signs[1])
    quality = np.minimum(*scores)
    strength = quality*np.exp(-.5*((t-x0)/(.75*radius))**2)
    peaks = edges.peak_list(strength*same, t, same & (quality > .35), 2., 4)
    need(peaks, "weak_upper_vertical")
    need(len(peaks) < 2 or peaks[1][1] < .85*peaks[0][1], "ambiguous_upper_vertical")
    return peaks[0]


def paired_trace(chart, eyes, profile, foot, level, top):
    """Find two-eye subpixel samples of one complete top or contact contour."""
    x = np.arange(np.ceil(profile.left+3.), profile.right-3., .6)
    a = depth(chart, profile, x, top and level > 0.)
    y = (level if top else foot)*a/chart.B
    l, r = [edges.offsets(chart, image, eye, x, y, a) for eye, image in enumerate(eyes)]
    valid = l[2] & r[2] & (l[1] == r[1]) & (abs(l[0]-r[0]) < 1.2)
    need(valid.size and valid.mean() > .25 and np.ptp(x[valid]) > .45*(profile.right-profile.left),
         "unsupported_upper" if top else "unsupported_contact")
    index = np.flatnonzero(valid)[::4]
    need(len(index) >= 8, "too_few_boundary_samples")
    return x[index], y[index]+.5*(l[0][index]+r[0][index])
