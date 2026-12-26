"""A finite vertical endpoint witness for two observed walls, not a depth predictor.

Assume the already observed gravity, walls and base footprint. A single height
moves the two projected junctions of every same 3D vertical edge. Profile
the unknown radiance per face, per patch and per eye. Never insert a Q6
sample or treat a blurred strip as evidence of two separate depth planes.
"""
from itertools import combinations
import math

import cv2
import numpy as np
from scipy.special import ndtr

from geometry_v11 import measure
from geometry_v11.joint import current, lines
from geometry_v11.optics import projective as pg
from geometry_v11.panels import need
from geometry_v11.quality import slabs, solid_evidence, visibility
from geometry_v11.v19 import acquire, discover_compact, refine
from shape_model import signal

MOVES = np.arange(-4., 4.01, .125)
ZERO = len(MOVES)//2
PIX = np.arange(-6, 7)
# Fractional x sites. Integrate vertically analytically. Shoulder 6 px
# includes five Gaussian widths at the larger of the two PSF hypotheses.
X = np.arange(PIX[0]-6., PIX[-1]+6., .25)+.125


def raise_top(pose, dh):
    side = pose.side.copy()
    side[0] += dh
    need(side[0] > 0., "no_height")
    return pg.Pose(pose.center+.5*dh*pose.axes[0], pose.axes, side, pose.cam)


def face_ids(pose):
    faces = lines.facing(pose.points(), pose.cam)
    need(faces[:, 1:].any(0).all(), "two_real_walls_required")
    result = {}
    for k, bit in enumerate(lines.BITS):
        if faces[:, k].any():
            index = bit if faces[1, k] else 0
            a, b = lines.BITS[lines.BITS != bit]
            result[k] = index+np.array([0, a, a+b, b])
    return result


def measure_components(first, second):
    """Within-half common residual and half contrast, kept in original pixels.

    For exchangeable independent temporal errors of equal variance the noise
    in the half-difference estimates the temporal part of the half-sum.
    Spatial structure can include model, calibration and matching biases.
    The MAD split is descriptive, not an independence claim or calibration.
    """
    a, b = map(np.asarray, (first, second))
    need(a.shape == b.shape and a.ndim == 1 and len(a) >= 4 and
         np.isfinite(a).all() and np.isfinite(b).all(), "unpaired_cells")
    mean, diff = .5*(a+b), .5*(a-b)
    def mad(x):
        return float(1.4826*np.median(abs(x-np.median(x))))
    total, temporal = mad(mean), mad(diff)
    shared = math.sqrt(max(0., total**2-temporal**2))
    return dict(cells=len(a), half_bias_px=[float(np.median(a)), float(np.median(b))],
                mean_bias_px=float(np.median(mean)), temporal_px=temporal,
                shared_px=shared, spread_px=total,
                persistent_floor_px=math.hypot(shared, 1./64.))


def tile_median(label, values, supported):
    key = label[supported]
    order = np.lexsort((values[supported], key))
    _, start, count = np.unique(key[order], return_index=True, return_counts=True)
    return values[supported][order[start+count//2]][count >= 3]


def native_noise(ev, pose):
    """Same 11x11 tile in each four-frame half, censored by geometry only."""
    cam, corners = pose.cam, pose.points()
    projections = lines.projection(corners, cam)
    fb = cam["fx"]*cam["baseline_mm"]
    q = ev.med[1:].astype(float)/64.
    result = {}
    for k, ids in face_ids(pose).items():
        if k == 0:
            continue
        inside = np.zeros((2, 480, 640), np.uint8)
        for layer, uv in zip(inside, projections, strict=True):
            cv2.fillConvexPoly(layer, np.rint(32.*uv[ids]).astype("i"), 1, shift=5)
        support = np.stack([cv2.erode(a, np.ones((11, 11), "u1"), borderValue=0)
                            for a in inside]).astype(bool)
        y, x = np.nonzero(support[0] & ev.pairs[1] & ev.pairs[2])
        # Floor and ceil must both be valid inside the right footprint.
        rx = x[None, :]-q[:, y, x]
        low, high = np.floor(rx).astype(int), np.ceil(rx).astype(int)
        valid = ((low >= 0) & (high < 640) & support[1, y, low.clip(0, 639)] &
                 support[1, y, high.clip(0, 639)]).all(0)
        axis = pose.axes[k]
        ray = np.column_stack([(x-cam["cx"])/cam["fx"], (y-cam["cy"])/cam["fy"], np.ones(len(x))])
        offset = corners[ids[0]]@axis
        need(abs(offset) > 1.e-8, "edge_on_wall")
        delta = q[:, y, x]-cam["d_cx"]-fb*(ray@axis/offset)
        label = y//11*640+x//11
        a, b = [tile_median(label, v, valid) for v in delta]
        result[str(k)] = measure_components(a, b) if len(a) >= 4 else dict(cells=len(a), unresolved=True)
    return result


def crossings(poly):
    """Vertical cross-sections of convex quadrilaterals on the fixed sensor grid.

    poly is [height, face, vertex, xy] in the patch coordinates. Shared edges
    have one owner at a tie. The depth field is never used to paint this patch.
    """
    start = poly[:, :, None, :, :]
    stop = np.roll(start, -1, axis=3)
    a, b = start[..., 0], stop[..., 0]
    x = X[:, None]
    valid = (np.minimum(a, b) <= x) & (x < np.maximum(a, b))
    ratio = (x-a)/np.where(valid, b-a, 1.)
    y = start[..., 1]+ratio*(stop[..., 1]-start[..., 1])
    lo = np.where(valid, y, np.inf).min(-1)
    hi = np.where(valid, y, -np.inf).max(-1)
    # Empty columns have zero integrated area everywhere.
    return np.where(lo <= hi, lo, hi), hi


def occupancy(sections, sigma):
    """Physical Gaussian point spread plus all visible faces and background."""
    lo, hi = sections
    weight = np.exp(-.5*((X[:, None]-PIX)/sigma)**2)
    weight /= weight.sum(0)
    occupied = (ndtr((hi[..., None]-PIX)/sigma)-ndtr((lo[..., None]-PIX)/sigma))
    # [height, face, xsub, y] -> [height, y*x, face]
    masks = occupied.swapaxes(-1, -2)@weight
    masks = masks.reshape(*masks.shape[:2], -1).transpose(0, 2, 1)
    background = 1.-masks.sum(-1, keepdims=True)
    need(masks.min() >= -1.e-7 and background.min() > -1.e-6, "overlap_geometry")
    return np.concatenate([masks, background.clip(0., 1.)], axis=-1)


def objective(a, pixels):
    """Two temporal fits, each tested on the other half.

    Pixel mixtures are linear in the unknown radiance of each region. A
    negligible grey-centred ridge handles a region outside this patch. The
    robust scale includes persistent texture rather than dividing it by 8.
    """
    y = pixels.T.astype(float)
    sigma = max(1., float(1.4826*np.median(abs(y[:, 0]-y[:, 1]))*.5))
    regularizer = 1.e-6*np.eye(a.shape[-1])
    center = np.median(y, axis=0)
    y = y-center
    curves, contrast = [], []
    for part in (0, 1):
        obs = y[:, part]
        w = np.ones((len(a), len(obs)))
        for _ in range(3):
            prod = a.transpose(0, 2, 1)*w[:, None, :]
            fit = np.linalg.solve(prod@a+regularizer, prod@obs[:, None])[..., 0]
            fit = np.clip(fit+center[part], 0., 255.)-center[part]
            error = (a@fit[..., None])[..., 0]-obs
            w = 1./np.hypot(1., error/(3.*sigma))
        held = error + (obs-y[:, 1-part])
        raw = (np.hypot(held, sigma)-sigma).mean(1)
        best = int(raw.argmin())
        robust = 1.4826*np.median(abs(held[best]-np.median(held[best])))
        scale = max(sigma, float(robust))
        # Report only optical contrast actually present in the image.
        observed = np.percentile(obs, [10., 90.])
        contrast.append(float(np.ptp(observed)/scale))
        curves.append((raw-raw[best])/scale)
    return np.stack(curves), min(contrast)


def sample(frames, pose):
    """Both eyes and exactly the same physical corner throughout a height trace."""
    cam = pose.cam
    original = pose.points()
    faces = face_ids(pose)
    positions = [a+1 for a, b, _ in lines.visible(original, cam) if a ^ b == 1]
    need(len(positions) == 3, "no_three_verticals")
    projected = lines.projection(original, cam)
    scale = cam["fy"]/pose.center[2]
    offset = MOVES/scale
    vertices = np.repeat(original[None], len(offset), 0)
    vertices[:, 1::2] += offset[:, None, None]*pose.axes[0]
    uv = lines.projection(vertices, cam)
    vertices_of_faces = np.stack(list(faces.values()))
    topology = lines.facing(original, cam)
    ok = np.array([np.array_equal(topology, lines.facing(p, cam)) for p in vertices])
    # At the camera horizon, candidates that flip visibility are ineligible.
    # A minimum on such an endpoint is not proof of a finite upper edge.
    ok &= pose.side[0]+offset > 0.
    need(ok[ZERO] and ok.sum() >= 3, "no_endpoint_neighbourhood")
    part = []
    for i, key in enumerate(("left", "right")):
        observations = []
        for vertex in positions:
            c = np.rint(projected[i, vertex]).astype(int)
            x, y = c[:, None]+PIX
            need(x.min() > 1 and x.max() < 638 and y.min() > 1 and y.max() < 478, "clipped_endpoint")
            pixels = np.array([f[key][y[:, None], x].ravel() for f in frames], float)
            halves = pixels.reshape(2, 4, -1).mean(1)
            patch = uv[i][:, vertices_of_faces, :]-c
            # Invalid topologies can overlap. Fill with the reference geometry
            # for radiance profiling only; their costs remain excluded.
            patch[~ok] = patch[ZERO]
            observations.append((crossings(patch), halves))
        part.append(observations)
    return part, ok, projected[:, positions], scale


def winner(cost, valid):
    chosen = int(np.argmin(np.where(valid, cost, np.inf)))
    need(0 < chosen < len(MOVES)-1 and valid[chosen-1] and valid[chosen+1], "endpoint_at_limit")
    return chosen


def profile(samples, sigma):
    part, ok, projected, _ = samples
    traces = [[objective(occupancy(s, sigma), p) for s, p in eye] for eye in part]
    values = np.array([[v for v, _ in eye] for eye in traces])
    # Each trace belongs to one eye, one vertex and one temporal holdout.
    contrast = np.array([[v for _, v in eye] for eye in traces])
    use = (contrast >= 3.).all(0)
    need(use.sum() >= 2, "weak_endpoint_contrast")
    overall = values[:, use].mean((0, 1, 2))
    k = winner(overall, ok)
    estimates = [k]
    for curve in [*values[:, use].mean((1, 2)), *values[:, use].mean((0, 1))]:
        estimates.append(winner(curve, ok))
    need(np.ptp(MOVES[estimates]) <= .5, "unstable_endpoint_eyes_or_time")
    local = []
    for j in np.flatnonzero(use):
        costs = values[:, j, :, :]
        gain = costs[..., ZERO]-costs[..., k]
        peaks = MOVES[np.argmin(np.where(ok, costs, np.inf), axis=-1)]
        if gain.min() > 0. and np.max(abs(peaks-MOVES[k])) <= .5:
            local.append(int(j))
    # Two disjoint image patches per camera. Thin visible strips do not
    # become new independent corners by overlapping the same pixels twice.
    pairs = [(a, b) for a, b in combinations(local, 2)
             if np.min(np.max(abs(projected[:, a]-projected[:, b]), axis=-1)) >= len(PIX)+1]
    need(pairs, "no_two_independent_endpoints")
    return dict(shift_px=float(MOVES[k]), distinct_pairs=len(pairs),
                held_gain=float(overall[ZERO]-overall[k]), blur_px=sigma)


def proposal(frames, pose, audit):
    samples = sample(frames, pose)
    votes = []
    for sigma in (.8, 1.2):
        votes.append(profile(samples, sigma))
        audit["optical"] = list(votes)
    a, b = [v["shift_px"] for v in votes]
    need(a*b > 0. and abs(a-b) <= .5, "endpoint_blur_sensitive")
    change = .5*(a+b)/samples[-1]
    moved = raise_top(pose, change)
    need(np.array_equal(lines.facing(pose.points(), pose.cam), lines.facing(moved.points(), pose.cam)),
         "changed_visibility")
    need(np.allclose(moved.points()[::2], pose.points()[::2], atol=1.e-7, rtol=0.), "foot_moved")
    audit.update(shift_px=.5*(a+b), shift_mm=change)
    return moved


def solve(state, frames, baseline, audit):
    """Independent witness, installable only for an unresolved roof.

    A previous optical band fit is *undone* for the diagnostic comparison.
    Such a result is never installed over that band by the supplement.
    """
    signal(frames)
    chart, ev, seed = state.chart, state.evidence, state.proposal
    need(state.trace.get("floor_observed") and state.zones is None, "no_static_floor")
    need("dims" in baseline, "no_accepted_geometry")
    cam = chart.cam
    original = pg.Pose.read(baseline["corners"], cam)
    # Noise accounting stays descriptive and has no vote in a cap decision.
    try:
        audit["native"] = native_noise(ev, original)
    except measure.NUMERIC as exc:
        audit["native_unavailable"] = str(exc)[:72]
    need(baseline.get("review", {}).get("applied"), "no_reviewed_geometry")
    check = baseline["review"]["checks"]
    roof = check.get("roof_evidence")
    audit["roof"] = roof
    need(roof in ("unresolved", "band"), "prior_roof_or_unknown")
    if roof == "band":
        original = raise_top(original, -float(check["band"]["shift_mm"]))
    audit["attempted"] = True
    candidate = proposal(frames, original, audit)
    system = slabs.preparation(chart, ev.eyes, *ev.observed, seed, photometry=False)
    model, proof = refine._admit(system, candidate, baseline, check)
    engine = current.Refit(chart, ev.eyes, *ev.observed, model)
    visibility.check(frames, cam, model)
    solid_evidence.check(model, cam, ev.eyes, ev.observed, refit=engine)
    trace = {}
    acquire.half_check(trace, ev, engine, review=True)
    if state.trace.get("source") == "measured_compact":
        discover_compact.recheck(model, chart, ev, frames)
    audit["release"] = proof
    return dict(model, decision="stereo_endpoints")
