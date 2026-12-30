"""Conditional, cross-time and out-of-block evidence for one extra face mode."""
import numpy as np

from ...panels import need
from ..face_consensus import splits, WIDTH
from .surface import intersection


def partitions(uv, right):
    """Existing 11x11 split, plus a one-cell halo at projected right sites."""
    tile = np.floor_divide(right, (13, 11))
    code = tile[:, 1]*1024 + tile[:, 0]
    halo = np.array([i+1024*j for i in (-1, 0, 1) for j in (-1, 0, 1)])
    for test, train in splits(uv):
        blocked = (np.unique(code[test])[:, None] + halo).ravel()
        yield test, train & ~np.isin(code, blocked)


def _fit(design, values, target):
    """Affine view-space nuisance, with or without a deflection derivative."""
    if np.linalg.cond(design) > 20.:
        return None
    weight = np.ones(len(values))
    for _ in range(4):
        t = design.T*weight
        normal = t @ design
        if np.linalg.cond(normal) > 400.:
            return None
        beta = np.linalg.solve(normal, t @ values)
        weight = 1./np.hypot(1., (design@beta-values)/WIDTH)
    lever = np.einsum("ij,ji->i", target, np.linalg.solve(normal, target.T))
    return target @ beta, beta[-1], lever


def detect(uv, right, values, u, v, phi, derivative):
    """Train on first half and test last, and vice versa, on disjoint blocks.

    The frozen seed locates rays and defines the local tangent at a=0.
    Its eight-frame selection is shared by both arms. Only the newly fitted
    coefficients are cross-fitted. No fitted depth replaces a native sample.
    """
    n = len(uv)
    need(n >= 16 and values.shape == (n, 2), "few_half_samples")
    need(np.isfinite(values).all() and np.isfinite(derivative).all(), "bad_half_samples")
    quadrants = (u >= .5).astype(int) + 2*(v >= .5)
    centre, outside = phi >= .75, phi <= .5
    need(centre.sum() >= 2 and outside.sum() >= 4
         and len(np.unique(quadrants)) == 4, "missing_centre_or_rim")
    gains, amplitudes = [], []
    held = np.zeros(n, bool)
    columns = np.c_[uv, derivative]
    for test, train in partitions(uv, right):
        if train.sum() < 12 or not (centre[train].any() and outside[train].any()):
            continue
        x = columns[train]
        scale = x.std(axis=0)
        if min(scale[:2]) < 5.5 or scale[2] < 1.e-9:
            continue
        design = np.c_[np.ones(n), (columns - x.mean(axis=0))/scale]
        models = []
        for half in range(2):
            for width in (3, 4):
                models.append(_fit(design[train, :width], values[train, half],
                                   design[test, :width]))
        if any(m is None for m in models):
            continue
        # Same held sites in the flat and curved scores, including both directions.
        ok = np.max([m[2] for m in models], axis=0) <= 1.
        if not np.any(ok):
            continue
        held[test] = ok
        ids = np.flatnonzero(test)[ok]
        change = []
        for half in range(2):
            flat, bowed = models[2*half:2*half+2]
            other = values[ids, 1-half]
            change.append(np.hypot(other-flat[0][ok], WIDTH)
                          - np.hypot(other-bowed[0][ok], WIDTH))
        # One vote per held spatial block, not one vote per Q6 address.
        _, block = np.unique(uv[ids]//11, axis=0, return_inverse=True)
        block = block.ravel()
        counts = np.bincount(block)
        gains.extend(np.stack([np.bincount(block, diff)/counts for diff in change], axis=1))
        amplitudes.append([models[k][1]/scale[2] for k in (1, 3)])

    need(len(amplitudes) >= 4 and 2*held.sum() >= n and centre[held].any()
         and outside[held].any() and len(np.unique(quadrants[held])) == 4, "weak_holdout")
    low, mid, high = np.percentile(amplitudes, [25, 50, 75], axis=0)
    need(np.min(low) > 0. or np.max(high) < 0., "unstable_sign")
    peak = np.max(abs(derivative))
    need(peak*min(abs(mid)) >= 1./64., "subcode_change")
    gain = np.asarray(gains)
    need(np.min(gain.mean(axis=0)) > 0. and (2*(gain > 0.).sum(axis=0) > len(gain)).all(),
         "no_bidirectional_gain")
    return dict(reason="selected", sign=int(np.sign(mid[0])), held=int(held.sum()),
                blocks=len(gains), folds=len(amplitudes), half_mm=mid.tolist(),
                gain_px=gain.mean(axis=0).tolist(), unit_mm=float(WIDTH/peak))


def gather(pose, obs, ev):
    """Read half-window medians at exactly the original native 7x7 representatives."""
    cam = pose.cam
    pos = obs.ray[:, :2]*[cam["fx"], cam["fy"]] + [cam["cx"], cam["cy"]]
    uv = np.rint(pos).astype(int)
    x, y = uv.T
    code, valid = ev.observed
    need(len(uv) and np.allclose(pos, uv, atol=1.e-6, rtol=0.)
         and np.all((x >= 0) & (x < code.shape[1]) & (y >= 0) & (y < code.shape[0]))
         and valid[y, x].all() and np.array_equal(code[y, x]/64.-cam["d_cx"], obs.code),
         "not_original_native")
    halves = ev.med[1:3, y, x].T
    common = (ev.pairs[1:3, y, x].T & (halves > 0) & (halves < 6144)).all(axis=1)
    result = {}
    for face in range(3):
        ids = (obs.ray[:, 3] == face) & common
        try:
            need(ids.sum() >= 16, "few_half_samples")
            p = intersection(pose, obs.ray[ids, :3], face, obs.index[face])
            right = uv[ids].copy()
            right[:, 0] -= np.rint(p.disparity + cam["d_cx"]).astype(int)
            result[face] = detect(uv[ids], right, halves[ids]/64.-cam["d_cx"],
                                  p.u, p.v, p.phi, p.amplitude_jac)
        except (ValueError, np.linalg.LinAlgError, FloatingPointError) as exc:
            result[face] = dict(reason=str(exc)[:80] or "undetermined")
    return result
