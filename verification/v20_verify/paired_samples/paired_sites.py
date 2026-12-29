"""Prospective cross-half probe plan, for an offline side-by-side comparison.

After verification, review and local.certify, and before reading a challenge:

    texture = repeatable.prospective(initial)
    alternative, explanation = candidate(initial, raw8, texture)

The caller owns header, time and identity verification. Neither input engine
is mutated. The return is a normal current.Refit (the texture engine itself
on fallback) and a flat scalar summary. No live-frame input or re-selection.
"""
import numpy as np

from udp_contest_v9 import DTYPE, reliable
from geometry_v11.joint import current
from geometry_v11.panels import need
from geometry_v11.v20.reentry import repeatable


def _cross(raw8, med, y, x):
    """Sparse integer Q6 samples only. A read cannot vote for its own reference."""
    q = np.stack([frame["disp_q"][y, x] for frame in raw8])
    c = np.stack([frame["conf"][y, x] for frame in raw8])
    strong = reliable(q, c) & ((c & 192) == 192)
    q = q.astype(np.int32)
    q[~strong] = 65535
    refs = med[:, y, x].astype(np.int32)
    # Match the existing upper median of strong native words exactly. A
    # different burst or a changed reference must not silently change votes.
    for ref, reads in zip(refs, (q, q[:4], q[4:]), strict=True):
        pick = (reads < 65535).sum(0)//2
        need(np.array_equal(np.sort(reads, axis=0)[pick, np.arange(len(x))], ref),
             "inconsistent_burst_median")
    first = (strong[:4] & (abs(q[:4]-refs[2]) <= 15)).sum(0)
    last = (strong[4:] & (abs(q[4:]-refs[1]) <= 15)).sum(0)
    return np.minimum(first, last)


def _cells(face, bands):
    """Use the same eight address lists as the initial Patches footprint."""
    labels = np.full((2, len(face)), -1, np.int8)
    for rank, block in enumerate(bands):
        ids = np.searchsorted(face, block)
        need((ids < len(face)).all() and np.array_equal(face[ids], block), "wrong_bands")
        labels[rank//4, ids] = rank % 4
    need(len(bands) == 8 and (labels >= 0).all(), "missing_quartile")
    return labels


def _texture(eyes, x, y, ix):
    # 3x3 derivative and 5x5 mean require a three-pixel border. Restrict
    # the two temporary float gradient images to the eligible footprint.
    def strength(image, cols):
        x0, x1 = cols.min()-3, cols.max()+4
        y0, y1 = y.min()-3, y.max()+4
        return repeatable.strength(image[y0:y1, x0:x1], cols-x0, y-y0)
    return np.minimum(strength(eyes[0], x), strength(eyes[1], ix))


def _covered(selected, labels):
    # Same minimum count and minimum quartile support as patterned().
    if selected.sum() < max(24, .5*len(selected)):
        return False
    for axis in labels:
        for quarter in range(4):
            block = axis == quarter
            if selected[block].sum() < max(1, .25*block.sum()):
                return False
    return True


def _choose(old, labels, x, y, eligible, votes, texture):
    """Maximise the smaller cross-half count, with binocular texture for ties.

    Keep the exact original 4 by 4 occupancy and the four axis extrema.
    Existing weak sites may be retained to meet a quota. New sites must
    have at least two independent hits each way. Fallback is per face.
    """
    if not _covered(old, labels) or not eligible[old].all():
        return old, "texture_coverage"
    if not np.isfinite(texture[eligible]).all() or np.ptp(texture[eligible]) == 0.:
        return old, "weak_texture"
    usable = eligible & ((votes >= 2) | old)
    selected = np.zeros_like(old)
    original = np.flatnonzero(old)
    for axis in (x, y):
        coords = axis[original]
        selected[original[[coords.argmin(), coords.argmax()]]] = True
        usable &= (axis >= coords.min()) & (axis <= coords.max())
    cell = 4*labels[0]+labels[1]
    target = np.bincount(cell[old], minlength=16)
    pinned = np.bincount(cell[selected], minlength=16)
    for key, n in enumerate(target-pinned):
        if n <= 0:
            continue
        ids = np.flatnonzero((cell == key) & usable & ~selected)
        if len(ids) < n:
            return old, "cell_coverage"
        rank = np.lexsort((~old[ids], -texture[ids], -votes[ids]))
        selected[ids[rank[:n]]] = True
    need(np.array_equal(np.bincount(cell[selected], minlength=16), target), "changed_quotas")
    if not _covered(selected & (votes >= 2), labels):
        return old, "cross_coverage"
    if votes[selected].sum() <= votes[old].sum():
        return old, "no_gain"
    return selected, "changed"


def _check(initial, raw8, texture):
    need(initial.trace.get("local_certified") is True, "uncertified_tracking")
    need(len(raw8) == 8 and all(type(a) is np.ndarray and a.dtype == DTYPE
         and a.shape == (480, 640) and a.flags.c_contiguous and not a.flags.writeable
         for a in raw8), "read_only_burst")
    base = initial.engine
    need(isinstance(texture, current.Refit) and texture.family == base.family
         and texture.cam == base.cam == dict(initial.chart.cam)
         and np.array_equal(texture.start, base.start)
         and np.array_equal(texture.start, initial.proposal["corners"])
         and texture.patch.supported == base.patch.supported, "wrong_texture_anchor")


def _keys(patch, face):
    return patch.y[face]*640 + patch.x[face]


def candidate(initial, raw8, texture):
    """Build once, from the original eight read-only packed arrays and no later data."""
    _check(initial, raw8, texture)
    ev, whole, old = initial.evidence, initial.engine.patch, texture.patch
    info = dict(changed=False, reason="original_plan", changed_faces=0, replaced=0,
                min_vote_gain=0, addresses=int(len(old.x)))
    if texture is initial.engine or initial.trace.get("texture_probes") is not True:
        return texture, info
    q = ev.observed[0]
    valid = repeatable.shared(ev)
    need(repeatable.distributed(whole, valid), "wrong_shared_support")
    x, y = whole.x, whole.y
    need(np.array_equal(old.reference*64., q[old.y, old.x]), "wrong_texture_reference")
    ix = x - np.rint(q[y, x].astype(np.float32)/64.).astype(int)
    eligible = (valid[y, x] & (ix >= 3) & (ix < q.shape[1]-3)
                & (x >= 3) & (x < q.shape[1]-3) & (y >= 3) & (y < q.shape[0]-3))
    # The full footprint can have more than 600 accepted sites. Never
    # reconstruct a dense mask from its sparse representatives.
    chosen = valid.copy()
    expected, changes = [], {}
    for k, face, bands, actual in zip(whole.supported, whole.by_face, whole.regions,
                                       old.by_face, strict=True):
        prefix = "face_"+str(k)
        expected.append(_keys(old, actual))
        info[prefix+"_count"] = int(len(actual))
        if not 48 <= len(face) < 600:
            info[prefix] = "dense" if len(face) == 600 else "small"
            continue
        keys = _keys(whole, face)
        prior = np.isin(keys, expected[-1], assume_unique=True)
        need(np.array_equal(keys[prior], expected[-1]) and valid[y[face], x[face]][prior].all(),
             "unexpected_texture_sites")
        # Reproduce the texture mask for this thin face even if another
        # face changes. A fallback must not restore the larger uncut mask.
        chosen[y[face], x[face]] = prior
        ok = eligible[face]
        if not (ok & ~prior).any():
            info[prefix] = "no_alternatives"
            continue
        votes = np.zeros(len(face), int)
        signals = np.zeros(len(face), np.float32)
        ids = face[ok]
        votes[ok] = _cross(raw8, ev.med, y[ids], x[ids])
        signals[ok] = _texture(ev.eyes, x[ids], y[ids], ix[ids])
        use, status = _choose(prior, _cells(face, bands), x[face], y[face], ok,
                              votes, signals)
        info[prefix] = "plan_reverted" if status == "changed" else status
        info[prefix+"_paired_sites"] = int((votes >= 2).sum())
        info[prefix+"_prior_votes"] = int(votes[prior].sum())
        if status == "changed":
            expected[-1] = keys[use]
            chosen[y[face], x[face]] = use
            changes[prefix] = (int((use & ~prior).sum()), int(votes[use].sum()-votes[prior].sum()))
    if not changes:
        info["reason"] = "no_face_change"
        return texture, info
    need(not (chosen & ~valid).any(), "unsupported_site")
    if not repeatable.distributed(whole, chosen):
        return texture, dict(info, reason="distribution_fallback")
    # Rebuild the entire Jacobian, ray table, reference words and runtime
    # measurement regions through the production constructor, exactly once.
    try:
        engine = current.Refit(initial.chart, ev.eyes, q, chosen, initial.proposal)
    except ValueError:
        return texture, dict(info, reason="refit_fallback")
    new = engine.patch
    if new.supported != old.supported or len(new.by_face) != len(expected) or not all(
            np.array_equal(_keys(new, face), keys)
            for face, keys in zip(new.by_face, expected, strict=True)):
        return texture, dict(info, reason="footprint_fallback")
    for prefix, (moved, gain) in changes.items():
        info[prefix] = "changed"
        info[prefix+"_replaced"] = moved
        info[prefix+"_min_vote_gain"] = gain
        info["replaced"] += moved
        info["min_vote_gain"] += gain
    return engine, dict(info, changed=True, reason="paired_sites", changed_faces=len(changes))
