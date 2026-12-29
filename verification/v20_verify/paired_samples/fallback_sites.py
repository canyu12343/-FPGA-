"""A single prospective layout for a specific texture-to-shared fallback.

candidate(final, raw8, repeatable.prospective(final)) -> (Refit, scalar dict).
Only the eight certified initialization exposures are permitted. No fit
residual, future frame or challenge result ranks sites. Neither engine is
mutated. The caller continues to use the ordinary motion and challenge gates.
"""
import numpy as np

from geometry_v11.joint import current
from geometry_v11.panels import need
from geometry_v11.v20.reentry import repeatable
from paired_sites import _cells, _check, _cross, _keys, _texture
from site_trace import _check_counts, _minimum, projection


def _plan(final, raw8, face, bands, shared, selected, rejected):
    """Restore accepted sites, never remove a rejected core observation."""
    patch, ev = final.engine.patch, final.evidence
    x, y = patch.x[face], patch.y[face]
    wide, keep = shared[y,x], selected[y,x].copy()
    need((~keep | wide).all(), "not_shared")
    required = _minimum(rejected)
    need(required <= wide.sum(), "invalid_shared_ratio")
    if not (wide & ~keep).any():
        return wide, "unchanged"
    # Retain the full shared span, then at least half of each populated
    # intersection of the original X and Y quartiles. Full evidence and
    # live appearance checks outside this sparse plan remain mandatory.
    sites = np.flatnonzero(wide)
    for axis in (x, y):
        coords = axis[sites]
        keep[sites[[coords.argmin(), coords.argmax()]]] = True
    bx, by = _cells(face, bands)
    cell = 4*bx+by
    occupancy = np.bincount(cell[wide], minlength=16)
    floor = (occupancy+1)//2
    q = ev.observed[0]
    ix = x - np.rint(q[y,x].astype(np.float32)/64.).astype(int)
    allowed = (wide & ~keep & (ix >= 3) & (ix < q.shape[1]-3) & (x >= 3)
               & (x < q.shape[1]-3) & (y >= 3) & (y < q.shape[0]-3))
    ids = np.flatnonzero(allowed)
    texture = np.zeros(len(x), np.float32)
    hits = np.zeros(len(x), int)
    if len(ids):
        hits[ids] = _cross(raw8, ev.med, y[ids], x[ids])
        texture[ids] = _texture(ev.eyes, x[ids], y[ids], ix[ids])
        allowed &= (hits >= 2) & np.isfinite(texture)
    # Fill uncovered cells first. For the remaining ratio shortfall,
    # distribute additions by the next fraction of each cell's occupancy.
    load = np.full(len(x), np.inf)
    have = np.bincount(cell[keep], minlength=16)
    for key in np.flatnonzero(occupancy):
        ids = np.flatnonzero(allowed & (cell == key))
        order = ids[np.lexsort((-hits[ids], -texture[ids]))]
        n = max(0, int(floor[key]-have[key]))
        if len(order) < n:
            return wide, "cell_reserve_short"
        keep[order[:n]] = True
        load[order[n:]] = (have[key]+np.arange(n+1, len(order)+1))/occupancy[key]
    missing = max(0, required-int(keep.sum()))
    if missing:
        reserve = np.flatnonzero(np.isfinite(load))
        if len(reserve) < missing:
            return wide, "ratio_reserve_short"
        rank = np.lexsort((-hits[reserve], -texture[reserve], load[reserve]))
        keep[reserve[rank[:missing]]] = True
    need((~keep | wide).all() and keep.sum() >= max(12., .39*(keep.sum()+rejected))
         and (np.bincount(cell[keep], minlength=16) >= floor).all(), "incomplete_layout")
    return keep, "restored" if not np.array_equal(keep, wide) else "full_required"


def candidate(final, raw8, nominal):
    """Only act when the projected fraction, by itself, vetoed a texture plan."""
    _check(final, raw8, nominal)
    info = dict(changed=False, original_addresses=int(len(nominal.patch.x)))

    def unchanged(reason):
        return nominal, dict(info, reason=reason)

    if nominal is final.engine:
        return unchanged("original_engine")
    if final.trace.get("texture_probes") is not False:
        return unchanged("no_texture_fallback")
    ev, whole, old = final.evidence, final.engine.patch, nominal.patch
    need(np.array_equal(old.reference*64., ev.observed[0][old.y,old.x]),
         "wrong_shared_reference")
    shared = repeatable.shared(ev)
    if not repeatable.distributed(whole, shared):
        return unchanged("shared_distribution")
    texture = repeatable.patterned(whole, ev.eyes, ev.observed[0], shared)
    if texture is shared or not repeatable.distributed(whole, texture):
        return unchanged("no_distributed_texture")
    before = projection(final, dict(shared=shared, texture=texture))
    full, narrow = before["shared"], before["texture"]
    _check_counts(old, full)
    lost = [k for k in whole.supported if not narrow[k]["probes"]]
    info["short_faces"] = len(lost)
    if (not lost or any(narrow[k]["status"] != "projection_fraction" for k in lost)
            or any(narrow[k]["probes"] and k not in whole.supported for k in narrow)
            or any(full[k]["rejected"] != narrow[k]["rejected"] for k in narrow)):
        return unchanged("not_fraction_only")
    keep = shared.copy()
    expected = []
    for k, face, bands, prior in zip(whole.supported, whole.by_face, whole.regions,
                                     old.by_face, strict=True):
        prefix = "f"+str(k)
        expected.append(_keys(old, prior))
        if not 48 <= len(face) < 600:
            info[prefix+"_plan"] = "preserved"
            continue
        x, y = whole.x[face], whole.y[face]
        need(np.array_equal(_keys(whole, face)[shared[y,x]], expected[-1]),
             "wrong_shared_engine")
        use, status = _plan(final, raw8, face, bands, shared, texture, full[k]["rejected"])
        keep[y,x] = use
        expected[-1] = _keys(whole, face)[use]
        info[prefix+"_plan"] = status
        info[prefix+"_required"] = _minimum(full[k]["rejected"])
        info[prefix+"_shared"] = full[k]["accepted"]
        info[prefix+"_texture"] = narrow[k]["accepted"]
        info[prefix+"_planned"] = int(use.sum())
    if np.array_equal(keep, shared):
        return unchanged("no_supported_subset")
    if ((texture & ~keep).any() or (keep & ~shared).any()
            or not repeatable.distributed(whole, keep)):
        return unchanged("distribution_fallback")
    planned = projection(final, dict(planned=keep))["planned"]
    if (any(planned[k]["rejected"] != full[k]["rejected"] for k in full)
            or [k for k in planned if planned[k]["probes"]] != whole.supported):
        return unchanged("projection_fallback")
    # Exactly one constructor. The stock projection and coverage tests must
    # agree with the independent counts, including all original rejections.
    try:
        engine = current.Refit(final.chart, ev.eyes, ev.observed[0], keep, final.proposal)
    except ValueError:
        return unchanged("refit_fallback")
    new = engine.patch
    if (new.supported != old.supported or len(new.by_face) != len(expected)
            or not all(np.array_equal(_keys(new, ids), keys)
                       for ids, keys in zip(new.by_face, expected, strict=True))):
        return unchanged("footprint_fallback")
    _check_counts(new, planned)
    return engine, dict(info, changed=True, reason="projection_budget",
                        final_addresses=int(len(new.x)))
