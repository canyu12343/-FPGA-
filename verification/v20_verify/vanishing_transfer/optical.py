"""Independent stereo observation of an interior printed plane, in memory only.

Only rectified grayscale images, a LEFT region and an epipolar search interval
enter correspondence. The nominal principal point difference is subtracted
once, after all correspondence, fitting and validation decisions.
"""
from collections import Counter

import cv2
import numpy as np


R = 5                       # Non-overlapping 11 x 11 nominal support windows.
PAD = R + 4                 # Halo for the subpixel interpolation stencil.
MIN_SITES = 12
MAX_SITES = 240
DY, DX = (a.ravel().astype(float) for a in np.mgrid[-R:R+1, -R:R+1])
OFFSETS = np.arange(-2, 4, dtype=np.int32)
INTERPOLANT = np.linalg.inv(np.vander(OFFSETS, 6, increasing=True))


def _reject(reason, stats):
    return dict(ok=False, reason=reason, coeff=None, xy=np.empty((0, 2), np.int32),
                holdout_coeff=None, stats=stats)


def _region(shape, inside):
    p = np.asarray(inside)
    if p.shape == shape and p.dtype in (np.uint8, np.bool_):
        return np.ascontiguousarray(p != 0, dtype=np.uint8)
    if (p.ndim != 2 or p.shape[1] != 2 or len(p) < 3 or p.dtype.kind not in "iuf"
            or not np.isfinite(p).all() or np.max(np.abs(p.astype(float))) > 1.e6):
        return None
    mask = np.zeros(shape, np.uint8)
    cv2.fillPoly(mask, [np.rint(p).astype(np.int32)], 1)
    return mask


def _sites(image, region):
    safe = cv2.erode(region, np.ones((2*PAD+1,)*2, np.uint8),
                     borderType=cv2.BORDER_CONSTANT, borderValue=0)
    keys = cv2.goodFeaturesToTrack(image, 2400, .008, 4., mask=safe, blockSize=7)
    if keys is None:
        return []
    out = []
    for u, v in keys.reshape(-1, 2).astype(int):
        if safe[v, u]:
            out.append((int(u), int(v)))
            cv2.rectangle(safe, (u-2*R, v-2*R), (u+2*R, v+2*R), 0, -1)
            if len(out) == MAX_SITES:
                break
    return out


def _peak(source, target, xy, lo, hi, counts, direction):
    """Search the full valid strip. Even the reverse search ignores the mask."""
    u, v = xy
    h, w = target.shape
    x0, x1 = max(PAD, u+lo), min(w-1-PAD, u+hi)
    y0, y1 = max(PAD, v-2), min(h-1-PAD, v+2)
    if x1-x0 < 5:
        counts[direction+"_short_strip"] += 1
        return None
    patch = source[v-R:v+R+1, u-R:u+R+1]
    if patch.std() < 5.:
        counts[direction+"_flat"] += 1
        return None
    strip = target[y0-R:y1+R+1, x0-R:x1+R+1]
    score = cv2.matchTemplate(strip, patch, cv2.TM_CCOEFF_NORMED)
    _, best, _, (x, y) = cv2.minMaxLoc(score)
    if best < .75:
        counts[direction+"_weak"] += 1
        return None
    counts[direction+"_strong"] += 1
    score[max(0,y-2):y+3, max(0,x-2):x+3] = -1.
    competitor = float(score.max())
    if best-competitor < .08 or 1.-best > .65*(1.-competitor):
        counts[direction+"_ambiguous"] += 1
        return None
    return x+x0, y+y0


def _weights(t):
    """Six-tap Lagrange interpolation and its unquantized derivative."""
    one = np.ones_like(t)
    a, b = t*t, t*t*t
    return (np.stack((one, t, a, b, b*t, a*b), -1)@INTERPOLANT,
            np.stack((one*0., one, 2.*t, 3.*a, 4.*b, 5.*b*t), -1)@INTERPOLANT)


def _sample(image, x, y):
    i, j = np.floor(x).astype(np.int32), np.floor(y).astype(np.int32)
    wx, dx = _weights(x-i)
    wy, dy = _weights(y-j)
    z = image[j[..., None, None]+OFFSETS[:, None], i[..., None, None]+OFFSETS]
    rows = np.einsum("...ij,...j->...i", z, wx)
    value = np.sum(rows*wy, axis=-1)
    gx = np.einsum("...ij,...j,...i->...", z, dx, wy)
    gy = np.sum(rows*dy, axis=-1)
    value -= value.mean(axis=1, keepdims=True)
    sd = np.maximum(1., value.std(axis=1, keepdims=True))
    value /= sd
    jac = np.stack((gx, gy, gx*(DX/R), gx*(DY/R)), axis=-1)/sd[..., None]
    jac -= jac.mean(axis=1, keepdims=True)
    jac -= value[..., None]*(jac*value[..., None]).mean(axis=1, keepdims=True)
    return value, jac


def _align(left, right, a, b):
    """Symmetric local alignment, independent per site, no common plane input.

    Relative to integer anchors a, b, compare L(z-q/2) against R(z+q/2).
    qx is affine over midpoint z and qy is constant. This accommodates shear
    without assigning the disparity of a nearby strong edge to the centre.
    Each eye gets the same interpolation and local contrast normalization.
    """
    p = np.zeros((len(a), 4))
    for iteration in range(9):
        hx = .5*(p[:, :1]+p[:, 2:3]*(DX/R)+p[:, 3:4]*(DY/R))
        hy = .5*p[:, 1:2]
        l, jl = _sample(left, a[:, :1]+DX-hx, a[:, 1:]+DY-hy)
        r, jr = _sample(right, b[:, :1]+DX+hx, b[:, 1:]+DY+hy)
        jac = .5*(jl+jr)
        jt = jac.swapaxes(1, 2)
        normal = jt@jac
        rhs = jt@(l-r)[..., None]
        step = np.linalg.solve(normal+1.e-7*np.eye(4), rhs)[..., 0]
        change = np.abs(step).max(axis=1)
        if iteration == 8 or change.max() < .001:
            break
        p += np.clip(step, -.75, .75)
        # Bound the interpolation stencil. Saturated estimates fail below.
        p[:, :2] = np.clip(p[:, :2], -1.2, 1.2)
        p[:, 2:] = np.clip(p[:, 2:], -1., 1.)
    # The original integer LEFT centre is z-q(z)/2 = 0.
    dx, dy, sx, sy = p.T
    qx = (dx+.5*sy*dy/R)/(1.-.5*sx/R)
    disp = a[:, 0]-b[:, 0]-qx
    vertical = a[:, 1]-b[:, 1]-dy
    quality = 1.-.5*np.mean((l-r)**2, axis=1)
    eig = np.linalg.eigvalsh(normal)
    ok = ((quality >= .88) & (change < .035) & (eig[:, 0] > .002*eig[:, 3])
          & (np.abs(p[:, :2]).max(axis=1) < 1.2)
          & (np.abs(p[:, 2:]).max(axis=1) < 1.) & (np.abs(vertical) <= 1.25))
    return disp, vertical, quality, ok


def _fit(x, d):
    """Bound the leverage of isolated wrong matches in the TRAINING set."""
    w = np.ones(len(x))
    for _ in range(8):
        coef, _, rank, sv = np.linalg.lstsq(x*w[:, None], d*w, rcond=None)
        if rank != 3 or sv[-1] < .025*sv[0]:
            return None
        residual = np.abs(x@coef-d)
        scale = np.clip(2.5*np.median(residual), .07, .5)
        w = 1./np.sqrt(1.+(residual/scale)**2)
    return coef


def _plane(region, xy, other_xy, d, stats):
    # Fix spatial folds using only the supplied region. Neither the disparity
    # nor residuals from a preliminary fit may select the held-out witnesses.
    mom = cv2.moments(region, binaryImage=True)
    center = np.array([mom["m10"], mom["m01"]])/mom["m00"]
    cov = np.array([[mom["mu20"], mom["mu11"]], [mom["mu11"], mom["mu02"]]])/mom["m00"]
    var, axes = np.linalg.eigh(cov)
    if var[0] < 1.:
        return _reject("thin_region", stats)
    if var[1] < 1.15*var[0]:
        axes, var = np.eye(2), np.diag(cov)
    basis = axes/np.sqrt(var)
    z = (xy-center)@basis
    fold = (z[:, 0] >= 0).astype(int)+2*(z[:, 1] >= 0)
    x = np.column_stack((z, np.ones(len(xy))))
    def original(v):
        slope = basis@v[:2]
        return np.r_[slope, v[2]-center@slope]
    fits, errors = [], np.empty(len(d))
    for k in range(4):
        test = fold == k
        stats[f"block{k}_n"] = int(test.sum())
        train = ~test
        # Discard training points whose final interpolation stencils could
        # share a pixel with this block in either eye. Use actual independently
        # matched centres, never a predicted location in the right image.
        for points in (xy, other_xy):
            distance = np.abs(points[:, None, :]-points[None, test, :]).max(axis=2)
            train &= (distance > 2*PAD).all(axis=1)
        stats[f"block{k}_train"] = int(train.sum())
        if test.sum() < 2 or train.sum() < 7:
            return _reject("missing_block", stats)
        coeff = _fit(x[train], d[train])
        if coeff is None:
            return _reject("unobservable_block", stats)
        fits.append(original(coeff))
        errors[test] = x[test]@coeff-d[test]
        stats[f"block{k}_median_abs_px"] = float(np.median(np.abs(errors[test])))
    stats["held_p90_px"] = float(np.percentile(np.abs(errors), 90))
    stats["held_worst_median_px"] = max(stats[f"block{k}_median_abs_px"] for k in range(4))
    if stats["held_p90_px"] > .35 or stats["held_worst_median_px"] > .16:
        return _reject("held_block_disagreement", stats)
    safe = np.abs(errors) <= .30
    anchors = xy[safe]
    stats["inliers"] = len(anchors)
    if len(anchors) < MIN_SITES or np.min(np.bincount(fold[safe], minlength=4)) < 2:
        return _reject("insufficient_inliers", stats)
    stats["minor_rms_px"] = float(np.sqrt(max(0., np.linalg.eigvalsh(
        np.cov(anchors.T, bias=True))[0])))
    stats["relative_spread"] = float(np.sqrt(max(0., np.linalg.eigvalsh(
        np.cov(z[safe].T, bias=True))[0])))
    stats["hull_over_mask"] = float(cv2.contourArea(cv2.convexHull(anchors))/mom["m00"])
    if (stats["minor_rms_px"] < 5. or stats["relative_spread"] < .45 or
            stats["hull_over_mask"] < .20):
        return _reject("poor_coverage", stats)
    v = _fit(x[safe], d[safe])
    if v is None:
        return _reject("unobservable_plane", stats)
    residual = x[safe]@v-d[safe]
    stats["fitted_rms_px"] = float(np.sqrt(np.mean(residual**2)))
    if stats["fitted_rms_px"] > .15:
        return _reject("nonplanar_support", stats)
    return dict(ok=True, reason="ok", coeff=original(v), xy=anchors, stats=stats,
                holdout_coeff=np.asarray(fits))


def _pair(left, right, region, lo, hi):
    sites = _sites(left, region)
    stats = dict(sites=len(sites), patch_width=2*R+1)
    if len(sites) < MIN_SITES:
        return _reject("insufficient_texture", stats)
    counts, pairs = Counter(), []
    for a in sites:
        b = _peak(left, right, a, -hi, -lo, counts, "forward")
        if b is None:
            continue
        back = _peak(right, left, b, lo, hi, counts, "reverse")
        if back is not None:
            if max(abs(i-j) for i, j in zip(a, back)) <= 1:
                pairs.append((a, b))
            else:
                counts["cycle_mismatch"] += 1
    stats.update(counts)
    ambiguous = counts["forward_ambiguous"]+counts["reverse_ambiguous"]
    stats.update(mutual=len(pairs), ambiguous=ambiguous,
                 ambiguous_fraction=ambiguous/max(1, counts["forward_strong"]))
    if ambiguous >= 3 and stats["ambiguous_fraction"] >= .5:
        return _reject("ambiguous_print", stats)
    if len(pairs) < MIN_SITES:
        return _reject("insufficient_mutual", stats)
    a, b = np.asarray(pairs, np.int32).transpose(1, 0, 2)
    results = [_align(left, right, a[i:i+48], b[i:i+48]) for i in range(0, len(a), 48)]
    d, vertical, quality, good = (np.concatenate(column) for column in zip(*results))
    good &= (d >= lo) & (d <= hi)
    stats["aligned"] = int(good.sum())
    if good.sum() < MIN_SITES:
        return _reject("insufficient_alignment", stats)
    stats["vertical_p90_px"] = float(np.percentile(np.abs(vertical[good]), 90))
    stats["aligned_ncc_median"] = float(np.median(quality[good]))
    return _plane(region, a[good], b[good], d[good], stats)


def _average(images):
    if len(images) == 1:
        return np.ascontiguousarray(images[0])
    return np.rint(images.mean(axis=0, dtype=np.float32)).astype(np.uint8)


def observe(left, right, inside, d_cx, search=(0, 95)):
    """Return coeff=[a,b,c] with uL-uR-d_cx = a*uL+b*vL+c, in original pixels.

    left/right are uint8 HxW or matching static NxHxW arrays, inside is a
    left bool/uint8 mask or a polygon of (u,v) pairs. Only stats is intended
    for serialization. A rejection has no coefficients or usable support.
    """
    left, right = np.asarray(left), np.asarray(right)
    if (left.ndim not in (2, 3) or not left.size or left.shape != right.shape
            or left.dtype != np.uint8 or right.dtype != np.uint8 or min(left.shape[-2:]) < 2*PAD+1):
        return _reject("invalid_images", {})
    if left.ndim == 2:
        left, right = left[None], right[None]
    if (not isinstance(search, (tuple, list)) or len(search) != 2
            or not all(isinstance(x, (int, np.integer)) for x in search)
            or not 0 <= search[0] < search[1] <= 95):
        return _reject("invalid_search", {})
    if not isinstance(d_cx, (int, float, np.floating, np.integer)) or not np.isfinite(d_cx):
        return _reject("invalid_d_cx", {})
    region = _region(left.shape[1:], inside)
    if region is None or not region.any():
        return _reject("invalid_region", {})
    lo, hi = map(int, search)
    def measure(l, r):
        return _pair(_average(l), _average(r), region, lo, hi)
    extra = dict(images=len(left))
    if len(left) > 1:
        half = len(left)//2
        first = measure(left[:half], right[:half])
        last = measure(left[half:], right[half:])
        for k, part in enumerate((first, last)):
            extra[f"half{k}_status"] = part["reason"]
            extra.update({f"half{k}_{key}": value for key, value in part["stats"].items()})
        if not first["ok"] or not last["ok"]:
            return _reject("half_rejected", extra)
        points = np.vstack((first["xy"], last["xy"]))
        delta = first["coeff"]-last["coeff"]
        extra["half_p90_px"] = float(np.percentile(np.abs(points@delta[:2]+delta[2]), 90))
        if extra["half_p90_px"] > .12:
            return _reject("temporal_disagreement", extra)
    result = measure(left, right)
    result["stats"].update(extra)
    if result["ok"] and len(left) > 1:
        joined = np.vstack((points, result["xy"]))
        delta = np.stack((first["coeff"], last["coeff"]))-result["coeff"]
        shift = np.abs(joined@delta[:, :2].T+delta[:, 2])
        result["stats"]["group_p90_px"] = float(np.percentile(shift, 90, axis=0).max())
        if result["stats"]["group_p90_px"] > .12:
            return _reject("temporal_disagreement", result["stats"])
    if result["ok"]:
        result["coeff"][2] -= float(d_cx)
        result["holdout_coeff"][:, 2] -= float(d_cx)
    return result
