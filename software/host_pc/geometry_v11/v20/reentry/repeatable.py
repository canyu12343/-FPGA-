"""Prospective remeasurement sites, fixed before the next arrival.

All original proposal and whole-surface motion checks are mandatory.
Use independent repeatability of native samples, never target dimensions
or the next frame's residual. Every live fit still reads the new Q6 data.
"""
import cv2
import numpy as np

from ...joint import current
from ...panels import need


def shared(ev):
    """Each half has >=2 strong reads within 16 codes of its own median."""
    q, original = ev.observed
    a, b = ev.med[1:]
    both = original & ev.pairs[1] & ev.pairs[2]
    # Same 0.24 pixel drift budget as Patches.measure, integer Q6.
    return (both & (a > 0) & (b > 0) & (a < 6144) & (b < 6144)
            & (q > 0) & (q < 6144) & (cv2.absdiff(a, b) <= 15))


def distributed(patch, keep):
    """Do not concentrate on one corner or drop a required face."""
    valid = keep[patch.y, patch.x]
    for face, bands in zip(patch.by_face, patch.regions, strict=True):
        if (np.count_nonzero(valid[face]) < max(12, .5*len(face)) or
                any(np.count_nonzero(valid[block]) < max(1, .25*len(block)) for block in bands)):
            return False
    return True


def strength(image, x, y):
    # Magnitudes in both directions indicate optical localisation. The score
    # does not depend on the proposed disparity or on a later exposure.
    dx = cv2.Sobel(image, cv2.CV_32F, 1, 0)
    dy = cv2.Sobel(image, cv2.CV_32F, 0, 1)
    return cv2.blur(abs(dx) + abs(dy), (5, 5))[y, x]


def patterned(baseline, eyes, q, valid):
    """Pick native anchor addresses only. Keep dense surfaces unchanged."""
    if len(eyes) != 2 or not any(48 <= len(f) < 600 for f in baseline.by_face):
        return valid
    x, y = baseline.x, baseline.y
    # Sample the right texture at the actual observed disparity. Reject
    # out-of-frame projections rather than reading a clamped border.
    ix = x - np.rint(q[y, x].astype(np.float32)/64.).astype(int)
    eligible = (valid[y, x] & (ix >= 3) & (ix < q.shape[1]-3)
                & (x >= 3) & (x < q.shape[1]-3) & (y >= 3) & (y < q.shape[0]-3))
    texture = np.minimum(strength(eyes[0], x, y),
                         strength(eyes[1], ix.clip(0, q.shape[1]-1), y))
    chosen = valid.copy()
    changed = False
    # 600 is the current.Patches capacity. Only thinner footprints have
    # every native address present here. Preserve the dense sampling plan.
    # Include both X and Y quartiles, even if texture is concentrated.
    for face, bands in zip(baseline.by_face, baseline.regions, strict=True):
        if len(face) < 48 or len(face) >= 600:
            continue
        signal = texture[face[eligible[face]]]
        if len(signal) < 24 or not np.isfinite(signal).all() or np.ptp(signal) == 0.:
            continue
        good = np.zeros_like(eligible)
        for region, fraction in [(face, .60)] + [(b, .40) for b in bands]:
            ids = region[eligible[region]]
            ranked = ids[np.argsort(-texture[ids], kind="stable")]
            good[ranked[:int(np.ceil(fraction*len(region)))]] = True
        if np.count_nonzero(good[face]) < max(24, .5*len(face)) or any(
                np.count_nonzero(good[block]) < max(1, .25*len(block)) for block in bands):
            continue
        chosen[y[face], x[face]] = good[face]
        changed |= not np.array_equal(valid[y[face], x[face]], good[face])
    if not changed:
        return valid
    return chosen


def _ordinary(initial, keep):
    ev = initial.evidence
    return current.Refit(initial.chart, ev.eyes, ev.observed[0], keep, initial.proposal)


def _walls_only(initial, selected, voted, rebuild=_ordinary):
    """Texture on observed walls, without changing the roof denominator.

    The original mask includes negative evidence. Removing it on a different
    plane can promote an unsupported roof. Change only previously accepted
    wall sites, rebuild, and verify the entire ordered address list.
    """
    ev, original = initial.evidence, initial.engine
    p = original.patch
    q, observed = ev.observed
    if (initial.proposal.get("method") != "facets" or q.shape != (480, 640)
            or p.supported != [1, 2]):
        return original
    keep = observed.copy()
    changed = False
    for face in p.by_face:
        if 48 <= len(face) < 600:
            y, x = p.y[face], p.x[face]
            if np.any(selected[y, x] & ~voted[y, x]):
                return original
            if np.any(voted[y, x] & ~selected[y, x]):
                keep[y, x] &= selected[y, x]
                changed = True
    if not changed or not distributed(p, keep):
        return original
    try:
        refit = rebuild(initial, keep)
    except ValueError:
        return original
    after = refit.patch
    if after.supported != p.supported or len(after.by_face) != len(p.by_face):
        return original
    for src, dst in zip(p.by_face, after.by_face, strict=True):
        expected = src[keep[p.y[src], p.x[src]]]
        if (not np.array_equal(after.x[dst], p.x[expected]) or
                not np.array_equal(after.y[dst], p.y[expected])):
            return original
    initial.trace["isolated_probes"] = initial.trace["texture_probes"] = True
    return refit


def prospective(initial):
    """Pick the mask once for this anchor. No second try on a failed frame."""
    if hasattr(initial, "_shared_refit") or "shared_refit" in initial.trace:
        from .shared_refit import consume
        return consume(initial, _choose)
    return _choose(initial, _ordinary)


def _choose(initial, rebuild):
    need(initial.trace.get("local_certified") is True, "uncertified_tracking")
    ev, original = initial.evidence, initial.engine
    voted = shared(ev)
    if not distributed(original.patch, voted):
        return original
    selected = patterned(original.patch, ev.eyes, ev.observed[0], voted)
    # A subset can change which *other* plane passes Patches' minimum
    # coverage. Require the same support set, or retain the old plan.
    # All choices are made before any future exposure is accessible.
    promoted = 0
    for keep in ((selected, voted) if selected is not voted else (voted,)):
        if not distributed(original.patch, keep):
            continue
        try:
            candidate = rebuild(initial, keep)
        except ValueError:
            continue
        if candidate.patch.supported == original.patch.supported:
            initial.trace["texture_probes"] = keep is not voted
            return candidate
        if candidate.patch.supported == [0, 1, 2]:
            promoted += 1
    if promoted == 2:
        return _walls_only(initial, selected, voted, rebuild)
    return original
