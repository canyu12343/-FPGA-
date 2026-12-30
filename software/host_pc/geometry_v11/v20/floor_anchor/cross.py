"""Conditional leave-stop-out and spatial checks on the one floor scale."""
from hashlib import sha256

import numpy as np

from ...panels import need
from . import support as s, optic as o


def locations(visits, boxes, cam, q, qtrain):
    # One spatial vote, even when the floor is repeated at all three stops.
    good = s.exterior(cam, visits, boxes, q) & s.supported(qtrain, q).all(0)
    selected = []
    for parity in (False, True):
        ids = np.flatnonzero(good & (s.PARITY == parity))
        if len(ids) > 96:
            # Systematic sampling in scan order, with no optical rank or score.
            ids = ids[((np.arange(96)+.5)*len(ids)/96).astype(int)]
        s.broad(ids, cam)
        selected.extend(ids)
    ids = np.array(selected)
    # Left sites are 32 px apart. Also check the right support explicitly
    # after the floor shear, allowing the full interpolation/search margin.
    right = s.X[ids]-q[ids, 0]
    for y in np.unique(s.Y[ids]):
        row = np.sort(right[s.Y[ids] == y])
        need((np.diff(row) >= 16.).all(), "right_support_overlap")
    return ids


def groupings(ids, q):
    # Split on physical inverse depth. Never infer an angle correction from it.
    groups = {}
    for name, key in (("horizontal", s.X[ids]), ("range", q[ids, 0])):
        split = key > np.median(key)
        need(min(split.sum(), (~split).sum()) >= 12, "one_sided_support")
        groups[name] = split
    return groups


def evaluate(visits, samples, boxes, cam, up, h, audit):
    need(len(samples) == len(visits) == 3, "three_floor_samples_required")
    med = np.stack([a.bind(v) for a, v in zip(samples, visits, strict=True)])
    audit["support_sha256"] = [
        sha256(np.asarray(a.signatures, dtype="<u4").tobytes()
               + bytes.fromhex(a.images)+a.medians).hexdigest() for a in samples]
    q = s.prediction(cam, up, h)
    ids = locations(visits, boxes, cam, q, med[:, 0])
    blocks = (s.X[ids]//64) + (s.Y[ids]//64)*32
    folds = s.PARITY[ids]
    subsets = groupings(ids, q)
    patch = o.Patch.build(cam, up, h, ids)
    audit.update(sites=len(ids), cells=len(np.unique(blocks)), peak_px=patch.peak,
                 site_sha256=sha256(ids.astype("<u2").tobytes()).hexdigest(),
                 folds=[], directions={})
    train, quality = zip(*(patch.scan(v.train) for v in visits), strict=True)
    train = np.stack(train)
    quality = np.stack(quality)
    audit["training_texture"] = quality.mean(1).tolist()
    for mask in (folds, ~folds):
        need(quality[:, mask].mean(1).min() >= .5, "low_horizontal_texture")
    centre = train.mean(0)
    selected = o.sensitivity(centre, 0., blocks)
    shift = selected["shift_px"]
    audit["training"] = selected
    need(abs(shift) >= max(o.CODE, 3.*selected["sensitivity_px"]), "unresolved_scale")
    scale = 1./(1.+shift/patch.peak)
    audit["trial_scale"] = float(scale)

    # Precompute every leave-stop-out decision before inspecting held optics.
    # Both the excluded stop and the other spatial parity change in a fold.
    pending = []
    for i in range(3):
        other = train[np.arange(3) != i].mean(0)
        for test in (folds, ~folds):
            estimate = o.sensitivity(other[~test], shift, blocks[~test])
            need(estimate["shift_px"]*shift > 0., "opposite_scale")
            o.agree(selected, estimate, "unstable_training")
            pending.append((i, test, estimate))
    # No held sample can change the scale, site membership or weight.
    midpoint_x = cam["baseline_mm"]*.5
    new_height = scale*(h+up[0]*midpoint_x)-up[0]*midpoint_x
    predicted = s.prediction(cam, up, new_height)[ids]
    held_q = med[:, 1, ids]
    coverage = s.supported(held_q, predicted)
    audit["held_support"] = coverage.mean(1).tolist()
    need(coverage.mean(1).min() >= .75, "held_native_coverage")

    held, usable = zip(*(patch.scan(v.check) for v in visits), strict=True)
    held, usable = np.stack(held), np.stack(usable)
    after = np.stack([patch.cost(v.check, shift) for v in visits])
    for i, test, estimate in pending:
        need(usable[i, test].mean() >= .5, "held_texture_lost")
        local = patch.cost(visits[i].check, estimate["shift_px"])
        control = held[i, test, o.ZERO]
        gain = (control-local[test]).mean()
        common_gain = (control-after[i, test]).mean()
        record = dict(stop=i, parity=int(folds[test][0]), n=int(test.sum()),
                      textured=int(usable[i, test].sum()), native=int(coverage[i, test].sum()),
                      estimate=estimate, control=float(control.mean()), gain=float(gain),
                      common_gain=float(common_gain))
        audit["folds"].append(record)
        need(coverage[i, test].mean() >= .75, "one_sided_native_support")
        need(gain > 0. and common_gain > 0., "held_floor_not_improved")
        need(after[i, test].mean() < .25, "decorrelated_floor")

    # Use spatial contrasts as vetoes only. The model has exactly one scalar.
    # An average can hide an opposite roll at two stops, or a camera nudge.
    # Inspect each independently and also the higher precision pooled contrast.
    common = held.mean(0)
    validation = o.sensitivity(common, shift, blocks)
    audit["validation"] = validation
    o.agree(selected, validation, "different_half_scale")
    need(shift*validation["shift_px"] > 0., "opposite_half_scale")
    audit["stops"] = []
    for i, curves in enumerate(held):
        local = o.sensitivity(curves, shift, blocks)
        audit["stops"].append(local)
        o.agree(selected, local, "different_stop_scale")
        for key, split in subsets.items():
            a, b = (o.sensitivity(curves[m], shift, blocks[m]) for m in (split, ~split))
            local[key+"_contrast_px"] = a["shift_px"]-b["shift_px"]
            o.agree(a, b, "angular_floor_conflict_"+key)
            for m in (split, ~split):
                need((curves[m, o.ZERO]-after[i, m]).mean() > 0., "stop_regression")
    for key, split in subsets.items():
        evidence = [o.sensitivity(common[m], shift, blocks[m]) for m in (split, ~split)]
        audit["directions"][key] = evidence
        o.agree(*evidence, "angular_floor_conflict_"+key)
        for m in (split, ~split):
            need((common[m, o.ZERO]-after.mean(0)[m]).mean() > 0., "regional_regression")
    return float(scale)
