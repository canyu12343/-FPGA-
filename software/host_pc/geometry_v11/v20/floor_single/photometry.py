"""One independently measured VGA support plane, one conditional optical correction."""
from hashlib import sha256

import numpy as np

from ...panels import need
from ..floor_anchor import optic as op, support as old


PITCH = 20
Y, X = np.mgrid[20:480:PITCH, 20:640:PITCH].reshape(2, -1)
XX, YY = X[:, None]+old.DX, Y[:, None]+old.DY
PARITY = ((X//PITCH + Y//PITCH) & 1).astype(bool)


def expected(cam, n, h, x=XX, y=YY):
    """Predict raw disparity at LEFT pixels, preserving the measured roll."""
    need(h > 0. and n[1] < -.72 and abs(n[0]) < .25, "not_floor")
    dot = n[0]*(x-cam["cx"])/cam["fx"]+n[1]*(y-cam["cy"])/cam["fy"]+n[2]
    return cam["d_cx"]-cam["fx"]*cam["baseline_mm"]*dot/h


def outside(box, cam, q):
    right = X-q[:, 0]
    keep = ((right >= old.MOAT) & (right < 640-old.MOAT) &
            (q.min(1) > max(cam["d_cx"], 0.)+2.) & (q.max(1) < 94.))
    for key, x in (("left", X), ("right", right)):
        uv = np.asarray(box[key])
        need(uv.shape == (8, 2) and np.isfinite(uv).all(), "missing_outline")
        lo, hi = uv.min(0)-old.MOAT, uv.max(0)+old.MOAT
        keep &= (x < lo[0]) | (x > hi[0]) | (Y < lo[1]) | (Y > hi[1])
    return keep


def samples(ev, slot):
    # Use exactly the four-frame median and paired-return support from
    # optics.support.dense, not a new disparity source or a fitted depth.
    q, valid = ev.med[slot, YY, XX], ev.pairs[slot, YY, XX]
    return np.where(valid & (q > 0) & (q < 6144), q/64., 0.)


def locations(box, cam, q, training):
    good = outside(box, cam, q) & old.supported(training, q)
    ordered = []
    for parity in (False, True):
        ids = np.flatnonzero(good & (PARITY == parity))
        if len(ids) > 96:
            ids = ids[((np.arange(96)+.5)*len(ids)/96).astype(int)]
        z = np.c_[(X[ids]-cam["cx"])/cam["fx"], (Y[ids]-cam["cy"])/cam["fy"]]
        need(len(ids) >= 24 and (np.ptp(z, axis=0) > [.22, .10]).all(), "narrow_floor")
        need(np.linalg.cond((z-z.mean(0))/z.std(0)) < 5., "diagonal_floor")
        ordered.extend(ids)
    ids = np.array(ordered)
    right = X[ids]-q[ids, 0]
    for y in np.unique(Y[ids]):
        need((np.diff(np.sort(right[Y[ids] == y])) >= 16.).all(), "right_support_overlap")
    return ids


def patches(cam, n, h, ids):
    x, y = X[ids, None, None]+op.U, Y[ids, None, None]+op.V
    q = expected(cam, n, h, x, y)
    physical = q-cam["d_cx"]
    peak = float(physical.max())
    need(physical.min() > 0. and peak > 2., "invalid_floor_depth")
    return op.Patch(x, y, q, physical/peak, peak)


def average(part):
    need(len(part) == 4, "half_required")
    eyes = []
    for key in ("left", "right"):
        total = np.zeros((480, 640), np.uint16)
        for f in part:
            need(f[key].dtype == np.uint8, "rectified_gray_required")
            total += f[key]
        eyes.append(np.rint(total*.25).astype(np.uint8))
    return eyes


def groups(ids, q):
    out = {}
    for name, values in (("horizontal", X[ids]), ("range", q[ids, 0])):
        split = values > np.median(values)
        need(min(split.sum(), (~split).sum()) >= 12, "one_sided_support")
        out[name] = split
    return out


def estimate(frames, ev, box, cam, n, h, audit):
    """Only the first half chooses the scale. The old chart uses all eight."""
    q = expected(cam, n, h)
    train_q = samples(ev, 1)
    ids = locations(box, cam, q, train_q)
    strata = groups(ids, q)
    blocks = X[ids]//64 + (Y[ids]//64)*16
    folds = PARITY[ids]
    patch = patches(cam, n, h, ids)
    audit.update(sites=len(ids), peak_px=patch.peak, regions=len(np.unique(blocks)),
                 site_sha256=sha256(ids.astype("<u2").tobytes()).hexdigest(),
                 folds=[], directions={})
    train, usable = patch.scan(average(frames[:4]))
    need(min(usable[folds].mean(), usable[~folds].mean()) >= .5, "low_horizontal_texture")
    basis = op.sensitivity(train, 0., blocks)
    audit["training"] = basis
    shift = basis["shift_px"]
    need(abs(shift) >= max(op.CODE, 3.*basis["sensitivity_px"]), "unresolved_scale")
    scale = float(1./(1.+shift/patch.peak))
    audit["floor_scale"] = scale
    pending = []
    for test in (folds, ~folds):
        fit = op.sensitivity(train[~test], shift, blocks[~test])
        need(fit["shift_px"]*shift > 0., "opposite_scale")
        op.agree(basis, fit, "unstable_training")
        pending.append((test, fit))
    # No change to the sites, camera or candidates after this point.
    offset = .5*cam["baseline_mm"]*n[0]
    new_h = (h+offset)*scale-offset
    held_q = samples(ev, 2)[ids]
    coverage = old.supported(held_q, expected(cam, n, new_h)[ids])
    need(coverage.mean() >= .75, "held_native_coverage")
    eyes = average(frames[4:])
    held, visible = patch.scan(eyes)
    applied = patch.cost(eyes, shift)
    for test, fit in pending:
        local = patch.cost(eyes, fit["shift_px"])
        control = held[test, op.ZERO]
        gain = float((control-local[test]).mean())
        whole_gain = float((control-applied[test]).mean())
        audit["folds"].append(dict(held=int(folds[test][0]), n=int(test.sum()),
                                   train_texture=int(usable[~test].sum()),
                                   native=int(coverage[test].sum()), texture=int(visible[test].sum()),
                                   estimate=fit, control=float(control.mean()),
                                   gain=gain, whole_gain=whole_gain))
        need(coverage[test].mean() >= .75, "one_sided_native_support")
        need(visible[test].mean() >= .5, "held_texture_lost")
        need(gain > 0. and whole_gain > 0., "held_floor_not_improved")
        need(applied[test].mean() < .25, "decorrelated_floor")
    check = op.sensitivity(held, shift, blocks)
    audit["validation"] = check
    op.agree(basis, check, "different_half_scale")
    need(shift*check["shift_px"] > 0., "opposite_half_scale")
    for name, split in strata.items():
        sides = []
        for mask in (split, ~split):
            value = op.sensitivity(held[mask], shift, blocks[mask])
            value["gain"] = float((held[mask, op.ZERO]-applied[mask]).mean())
            sides.append(value)
        audit["directions"][name] = sides
        op.agree(*sides, "angular_conflict_"+name)
        need(min(side["gain"] for side in sides) > 0., "regional_regression")
    return scale
