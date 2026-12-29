"""Why did a certified eight-frame initializer retain its larger footprint?

summary(final, raw8[, nominal]) returns flat scalar diagnostics only. It
replays the prospective constructor on the anchor, never a challenge. Passing
the existing repeatable.prospective(final) engine also checks exact parity.
No mutation of final.trace. No image, coordinate or message-text export.
"""
import math
from types import SimpleNamespace

import cv2
import numpy as np

from geometry_v11 import panels
from geometry_v11.joint import current, lines
from geometry_v11.panels import need
from geometry_v11.v20.reentry import repeatable
from paired_sites import _check, _cross, _texture


def _bits(axes):
    return sum(1 << int(k) for k in axes)


def _minimum(rejected):
    """Smallest accepted A satisfying A >= max(12, .39*(A+R))."""
    a = max(12, (39*rejected + 60)//61)
    while a < .39*(a+rejected):
        a += 1
    return a


def projection(final, masks):
    """Mirror current.Patches up to its sampler. Count rejected core rays too.

    A mask over patch.x/y alone would silently lose this denominator.
    The result has no arrays and is checked against actual constructed engines.
    """
    start, cam = final.engine.start, final.chart.cam
    q = final.evidence.observed[0]
    normal, _ = lines.basis(start)
    views = lines.facing(start, cam)
    indices = np.where(views[1], lines.BITS, 0)
    left = panels.project(start, cam)
    fb = cam["fx"]*cam["baseline_mm"]
    rows = {name:{} for name in masks}
    for k, bit in enumerate(lines.BITS):
        if not views[:, k].any():
            continue
        a, b = lines.BITS[lines.BITS != bit]
        index = indices[k]
        quad = left[index+np.array([0, a, a+b, b])]
        dist = start[index] @ normal[k]
        patch = np.zeros(q.shape, "u1")
        cv2.fillConvexPoly(patch, np.rint(quad*32.).astype("i"), 1, shift=5)
        margin = cv2.distanceTransform(patch, cv2.DIST_L2, 3)
        peak = margin.max()
        inside = margin >= min(7., max(2., .45*peak))
        for name, mask in masks.items():
            y, x = np.nonzero(inside & mask)
            n = len(x)
            count, why = 0, "ok"
            if abs(dist) < .5:
                why = "plane_distance"
            elif peak < 3.:
                why = "thin_projection"
            else:
                pred = fb*(panels.rays(np.c_[x, y], cam) @ normal[k])/dist
                count = int(np.count_nonzero(abs(pred+cam["d_cx"]-q[y,x]/64.) < .8))
                if n < 12:
                    why = "few_core"
                elif count < 12:
                    why = "few_accepted"
                elif count < .39*n:
                    why = "projection_fraction"
            rows[name][k] = dict(core=int(inside.sum()), available=n, accepted=count,
                rejected=n-count, slack=count-max(12, math.ceil(.39*n)),
                add=max(0, _minimum(n-count)-count), fraction=round(count/n, 6) if n else None,
                status=why, probes=min(count, 600) if why == "ok" else 0)
    return rows


def _check_counts(patch, rows):
    counts = {int(k):len(face) for k, face in zip(patch.supported, patch.by_face, strict=True)}
    need(counts == {k:r["probes"] for k, r in rows.items() if r["probes"]},
         "projection_count_mismatch")


def _coverage(out, prefix, keep, face, bands, minimum):
    n = int(keep[face].sum())
    out[prefix+"_count"] = n
    out[prefix+"_slack"] = n - max(minimum, math.ceil(.5*len(face)))
    passed = out[prefix+"_slack"] >= 0
    for i, block in enumerate(bands):
        key = prefix+"_"+("x" if i < 4 else "y")+str(i % 4)
        margin = int(keep[block].sum()) - max(1, math.ceil(.25*len(block)))
        out[key+"_slack"] = margin
        passed &= margin >= 0
    return passed


def _pattern(ev, patch, face, bands, valid, out, key):
    """Reconstruct the exact per-face branches inside repeatable.patterned."""
    if len(ev.eyes) != 2:
        return "missing_eyes"
    if not 48 <= len(face) < 600:
        return "small" if len(face) < 48 else "dense"
    q = ev.observed[0]
    x, y = patch.x, patch.y
    ix = x - np.rint(q[y, x].astype(np.float32)/64.).astype(int)
    eligible = (valid & (ix >= 3) & (ix < q.shape[1]-3) & (x >= 3) & (x < q.shape[1]-3)
                & (y >= 3) & (y < q.shape[0]-3))
    ids = face[eligible[face]]
    out[key+"_eligible"] = len(ids)
    if len(ids) < 24:
        return "few_eligible"
    texture = np.zeros(len(x), np.float32)
    texture[ids] = _texture(ev.eyes, x[ids], y[ids], ix[ids])
    if not np.isfinite(texture[ids]).all() or np.ptp(texture[ids]) == 0:
        return "weak_texture"
    proposed = np.zeros_like(valid)
    for region, fraction in [(face, .60)] + [(b, .40) for b in bands]:
        pool = region[eligible[region]]
        ranked = pool[np.argsort(-texture[pool], kind="stable")]
        proposed[ranked[:math.ceil(fraction*len(region))]] = True
    if not _coverage(out, key+"_ranked", proposed, face, bands, 24):
        return "ranked_coverage"
    return "unchanged" if np.array_equal(proposed[face], valid[face]) else "selected"


def _burst(out, final, raw8, masks):
    ev, p = final.evidence, final.engine.patch
    x, y = p.x, p.y
    valid = masks["shared"][y, x]
    both = ev.pairs[1, y, x] & ev.pairs[2, y, x]
    usable = ((ev.med[:, y, x] > 0) & (ev.med[:, y, x] < 6144)).all(0)
    shift = abs(ev.med[1, y, x].astype(int)-ev.med[2, y, x].astype(int)) > 15
    votes = np.zeros(len(x), int)
    votes[valid] = _cross(raw8, ev.med, y[valid], x[valid])
    for k, face, bands in zip(p.supported, p.by_face, p.regions, strict=True):
        key = "f"+str(k)
        out[key+"_original_count"] = len(face)
        out[key+"_first_missing"] = int((~ev.pairs[1, y[face], x[face]]).sum())
        out[key+"_last_missing"] = int((~ev.pairs[2, y[face], x[face]]).sum())
        out[key+"_bad_code"] = int((both & ~usable)[face].sum())
        out[key+"_drift_gt15"] = int((both & usable & shift)[face].sum())
        for n in range(5):
            out[key+"_cross"+str(n)] = int((valid & (votes == n))[face].sum())
        out[key+"_texture_rule"] = _pattern(ev, p, face, bands, valid, out, key)
        for name, mask in masks.items():
            keep = mask[y,x]
            tag = key+"_"+name
            if name != "original":
                out[tag+"_distributed"] = _coverage(out, tag, keep, face, bands, 12)
            ids = face[keep[face]]
            # Descriptive only. Runtime sigma uses a different, new exposure.
            e = p.seed[ids] - p.reference[ids]
            e = e[abs(e) < .78]
            out[tag+"_anchor_sigma"] = (round(max(.10, float(np.median(
                abs(e-np.median(e))))*1.4826), 6) if len(e) else None)


def _attempt(final, keep, rows, name, out):
    if not repeatable.distributed(final.engine.patch, keep):
        out[name+"_attempt"] = "distribution"
        return None
    try:
        engine = current.Refit(final.chart, final.evidence.eyes, final.evidence.observed[0],
                               keep, final.proposal)
    except ValueError as exc:
        reason = str(exc)
        known = ("no_roof_range", "missing_wall_range", "unobservable_surface",
                 "insufficient_edges", "footprint_too_small", "unsupported_method")
        out[name+"_attempt"] = reason if reason in known else "refit_rejected"
        return None
    _check_counts(engine.patch, rows)
    out[name+"_refit_bits"] = _bits(engine.patch.supported)
    if engine.patch.supported != final.engine.patch.supported:
        out[name+"_attempt"] = "support_changed"
        return None
    out[name+"_attempt"] = "accepted"
    return engine


def summary(final, raw8, nominal=None):
    """x0..x3 and y0..y3 are original quartiles. Negative slack is a veto.

    The three projection stages count every stable ray inside Patches' margin.
    On dense faces, original/shared/texture coverage refers to the original
    sampled sites and can differ from the count after native resampling.
    """
    _check(final, raw8, final.engine if nominal is None else nominal)
    ev, original = final.evidence, final.engine
    shared = repeatable.shared(ev)
    # Also diagnose the unattempted texture plan when global coverage fails.
    texture = repeatable.patterned(original.patch, ev.eyes, ev.observed[0], shared)
    masks = dict(original=ev.observed[1], shared=shared, texture=texture)
    catalog = projection(final, masks)
    _check_counts(original.patch, catalog["original"])
    good = repeatable.distributed(original.patch, shared)
    out = dict(shared_distributed=bool(good), texture_distinct=texture is not shared,
               texture_attempt="not_reached", shared_attempt="not_reached")
    _burst(out, final, raw8, masks)
    for name, rows in catalog.items():
        out[name+"_support_bits"] = _bits(k for k, row in rows.items() if row["probes"])
        for k, row in rows.items():
            for field, value in row.items():
                out["f"+str(k)+"_"+name+"_projection_"+field] = value
    engine, route = None, "original"
    if good:
        if texture is not shared:
            engine = _attempt(final, texture, catalog["texture"], "texture", out)
            if engine is not None:
                route = "texture"
        else:
            out["texture_attempt"] = "same_as_shared"
        if engine is None:
            engine = _attempt(final, shared, catalog["shared"], "shared", out)
            if engine is not None:
                route = "shared"
    else:
        out["shared_attempt"] = "distribution"
    if engine is None:
        engine = original
        if (out.get("texture_refit_bits") == out.get("shared_refit_bits") == 7
                and original.patch.supported == [1, 2]):
            # Do not mutate the real trace or hide differences in the ordered sites.
            clone = SimpleNamespace(chart=final.chart, evidence=ev, engine=original,
                                    proposal=final.proposal, trace={})
            engine = repeatable._walls_only(clone, texture, shared)
            if engine is not original:
                route = "isolated"
    if nominal is not None:
        need((nominal is original) == (engine is original) and all(
            np.array_equal(getattr(engine.patch, k), getattr(nominal.patch, k))
            for k in ("ids", "x", "y", "reference")), "nominal_route_mismatch")
    out["route"] = route
    for k, face in zip(engine.patch.supported, engine.patch.by_face, strict=True):
        out["f"+str(k)+"_final_count"] = len(face)
    return out
