"""Height evidence for a lid narrower than a matching support window.

A single mixed transition cannot locate two edges. Fit one physical roof
with one vertical displacement and do not treat the radiance of the strip
as an independent disparity. The caller must check the original optical,
native-depth, geometric, visibility and footprint gates before publication.
"""
import numpy as np
from scipy.special import ndtr

from .. import measure
from ..joint import lines
from ..optics import projective as pg
from ..panels import need


def _samples(eyes, pose):
    # Sample native pixels, keeping integer coordinates even as the projected
    # relief moves. Different eyes intersect different columns of the roof.
    cam = pose.cam
    points = pose.points()
    need(lines.facing(points, cam)[1, 0], "occluded_lid")
    top = points[[1, 3, 7, 5]]
    projected = lines.projection(top, cam)
    width = np.ptp(projected[..., 0], axis=1)
    need(width.min() >= 24., "short_roof")
    scale = cam["fy"]/pose.center[2]
    moves = np.arange(-4., 4.01, .125)
    world = top[None]+(moves/scale)[:, None, None]*pose.axes[0]
    uv = lines.projection(world, cam)
    u = np.linspace(.12, .88, min(52, int(.75*width.min())))
    x = np.rint(projected[:, :, 0].min(1)[:, None]+width[:, None]*u).astype(int)
    need(np.all(np.diff(x, axis=1) > 0), "repeated_roof_columns")
    start = uv[:, :, :, None]
    delta = np.roll(start, -1, axis=2)-start
    dx = delta[..., 0]
    fraction = (x[:, None, None]-start[..., 0])/np.where(abs(dx) < 1.e-6, 1.e-6, dx)
    y = start[..., 1]+delta[..., 1]*fraction
    on = (fraction >= 0.) & (fraction < 1.) & (abs(dx) > 1.e-6)
    near = np.max(np.where(on, y, -1.e4), axis=2)
    far = np.min(np.where(on, y, 1.e4), axis=2)
    middle = len(moves)//2
    row = np.rint(.5*(near[:, middle]+far[:, middle])).astype(int)
    sy = row[..., None]+np.arange(-9, 10)
    h, w = eyes[0].shape
    safe = np.all((near >= far) & (near-far < 9.), axis=1)
    safe &= (x > 0) & (x < w-1) & (row >= 10) & (row < h-10)
    need(safe.all(), "unsafe_roof_projection")
    raw = np.array([eye[yy, xx[:, None]] for eye, xx, yy in zip(eyes, x, sy, strict=True)], float)
    return moves, near, far, sy, raw, scale


def _profile(samples, sigma):
    """Profile out the unknown lid colour, given foreground and background.

    The two Gaussian CDFs describe a single integrated optical transition.
    A saturated unconstrained intensity or a single step without a distinct
    middle layer is insufficient evidence for a height change.
    """
    moves, near, far, sy, values, _ = samples
    sky = np.median(values[..., :3], axis=-1)
    face = np.median(values[..., -3:], axis=-1)
    noise = np.sqrt(.5*(values[..., :3].var(-1)+values[..., -3:].var(-1))+3.**2)
    tc = sy[:, None, :, 3:-3]
    above = ndtr((far[..., None]-tc)/sigma)
    below = ndtr((tc-near[..., None])/sigma)
    inside = 1.-above-below
    observed = values[:, None, :, 3:-3]-sky[:, None, :, None]*above-face[:, None, :, None]*below
    mass = np.einsum("...i,...i->...", inside, inside)
    estimate = np.einsum("...i,...i->...", observed, inside)/np.maximum(1.e-9, mass)
    residual = observed-inside*np.clip(estimate, 0., 255.)[..., None]
    noise_px = noise[:, None, :, None]
    loss = (np.hypot(residual, noise_px)-noise_px).sum(axis=-1)
    dynamic = np.ptp(values, axis=-1)
    normalized = loss/np.maximum(12., dynamic[:, None])
    quality = dynamic/np.hypot(12., dynamic)/np.hypot(1., normalized.min(1))
    weight = np.min(quality, axis=0)**2
    need(weight.mean() >= .5, "weak_roof_profile")
    curves = normalized*weight
    trace = curves.sum(-1)/weight.sum()
    aggregate = trace.mean(0)
    winner = int(aggregate.argmin())
    need(0 < winner < len(moves)-1, "roof_out_of_range")
    left, right = np.array_split(curves, 2, axis=-1)
    estimates = [*trace.argmin(1), left.sum(-1).mean(0).argmin(),
                 right.sum(-1).mean(0).argmin(), winner]
    need(np.ptp(moves[estimates]) <= .5, "inconsistent_roof_halves")
    layer = estimate[:, winner]
    valid = np.all((layer > 0.) & (layer < 255.), axis=0)
    bright = np.all(layer > np.maximum(sky, face)+3.*noise, axis=0)
    dark = np.all(layer < np.minimum(sky, face)-3.*noise, axis=0)
    support = max(np.mean(valid & bright), np.mean(valid & dark))
    need(support > .5, "single_roof_transition")
    gain = float(aggregate[len(moves)//2]-aggregate[winner])
    need(gain > 0., "stationary_roof")
    return float(moves[winner]), float(support), gain


def inspect(eyes, pose):
    """Require agreement at two blur scales. Keep every base corner fixed."""
    samples = _samples(eyes, pose)
    first = _profile(samples, .8)
    second = _profile(samples, 1.2)
    need(abs(first[0]-second[0]) <= .5 and first[0]*second[0] > 0., "blur_sensitive_roof")
    pixels = .5*(first[0]+second[0])
    offset = pixels/samples[-1]
    side = pose.side.copy()
    side[0] += offset
    moved = pg.Pose(pose.center+.5*offset*pose.axes[0], pose.axes, side, pose.cam)
    need(lines.facing(moved.points(), pose.cam)[1, 0], "occluded_lid")
    return moved, dict(shift_px=pixels, shift_mm=float(offset),
                       contrast_fraction=min(first[1], second[1]), gain=min(first[2], second[2]))


def rear(system, pose, rims, cost):
    """With only a lid and one observed wall, move the opposite boundary.

    Changing all four vertices on the rear plane preserves the near wall
    and the height. Optical estimators share the same sensor, so agreement
    can veto a move but is not counted as extra independent information.
    """
    data = system.data
    need(data.counts[0] and np.count_nonzero(data.counts[1:]) == 1, "multiplane")
    k = int(1+np.argmax(data.counts[1:]))
    front = int(data.index[k])
    direction = pose.axes[k] if front == 0 else -pose.axes[k]
    a = (1+front) ^ (1 << k)
    b = a+(1 << (3-k))
    near = [a ^ (1 << k), b ^ (1 << k)]
    p = pose.points()
    proj = lines.projection(p, pose.cam)
    start = proj[:, a]
    segment = proj[:, b]-start
    length = np.linalg.norm(segment, axis=1)
    need(length.min() > 12., "weak_rim")
    normal = segment[:, [1, 0]]*[-1., 1.]/length[:, None]
    sep = np.einsum("ijk,ik->ij", proj[:, near]-start[:, None], normal)
    need(np.min(abs(sep)) >= 7. and sep.max()*sep.min() > 0., "narrow_rim")
    delta = lines.projection(p[[a, b]]+direction, pose.cam)-proj[:, [a, b]]
    sens = np.einsum("ijk,ik->ij", delta, normal)
    need(sens.max()*sens.min() > 0. and np.min(abs(sens)) > .06, "aperture")

    def move(span):
        side = pose.side.copy()
        side[k] += span
        return pg.Pose(pose.center+.5*span*direction, pose.axes, side, pose.cam)

    def estimator(group):
        pos = (group.edges[:, 0] == a) & (group.edges[:, 1] == b)
        need(pos.sum() >= 8, "weak_back")
        pixels = group.target[:, pos]-start[:, None]
        t = np.einsum("ijk,ik->ij", pixels, segment)/length[:, None]**2
        need(np.ptp(t, axis=1).min() > .5, "short_back")
        distance = np.einsum("ijk,ik->ij", pixels, normal)
        derivative = sens[:, 0, None]*(1.-t)+sens[:, 1, None]*t
        need(abs(derivative).min() > .01, "grazing_rim")
        span = distance/derivative
        mid = np.median(span)
        scale = np.median(abs(derivative))
        mad = np.median(abs(span-mid))*scale
        centers = np.median(span, axis=1)
        spread = abs(np.diff(centers)[0])*scale
        need(mad <= .5 and spread <= .25, "disagreeing_eyes")
        need(centers[0]*centers[1] > 0., "opposite_rim_directions")
        # Noise scale of the median for the two sets of optical readings.
        # Cap each eye at the same number of spatial votes as lines.extract.
        # This is a resolution check, not a confidence interval. The methods
        # reuse the pixels, so adding detectors cannot increase the sample size.
        n = min(float(pos.sum()), 14., length.min()/8.)
        resolution = 1.4826*mad*np.sqrt(np.pi/(4.*n))
        return mid, resolution

    proposals = []
    uncertainties = []
    original = cost(system, pose)
    for group in (*system.groups, rims):
        try:
            dz, uncertainty = estimator(group)
            if cost(system, move(dz)) < original:
                proposals.append(dz)
                uncertainties.append(uncertainty)
        except measure.NUMERIC:
            continue
    need(len(proposals) >= 2 and min(proposals)*max(proposals) > 0., "no_rim_consensus")
    need(np.ptp(proposals)*np.max(abs(sens)) <= .5, "inconsistent_rim")
    dz = float(np.median(proposals))
    result = move(dz)
    displacement = lines.projection(result.points()[[a, b]], pose.cam)-proj[:, [a, b]]
    magnitude = float(np.median(abs(np.einsum("ijk,ik->ij", displacement, normal))))
    resolution = float(np.median(uncertainties))
    need(magnitude >= resolution, "below_rim_resolution")
    need(cost(system, result) < original, "no_rim_gain")
    return result, dict(shift_mm=dz, axis=k, estimates=len(proposals),
                        shift_px=magnitude, resolution_px=resolution,
                        min_aperture_px=float(np.min(abs(sep))))
