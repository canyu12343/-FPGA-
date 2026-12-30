"""One-burst endpoint experiment. No registration, identities or grading inputs."""
import numpy as np

from ... import measure
from ...panels import need
from .appearance import METHODS, Data
from .evidence import Depth
from .region import Region, BLUR, ZERO


def _pick(curves, px):
    # Only the front-half central PSF selects a displacement.
    mean = curves[1].mean(0)
    idx = int(mean.argmin())
    alternate = [int(c.mean(0).argmin()) for c in (curves[0], curves[2])]
    minima = ((mean <= np.r_[np.inf, mean[:-1]]) & (mean <= np.r_[mean[1:], np.inf]))
    # Competing local minima more than one half pixel apart must be worse
    # in a majority of independent height bands.
    ambiguous = False
    for j in np.flatnonzero(minima & (abs(px-px[idx]) >= .5)):
        wins = int((curves[1, :, j] > curves[1, :, idx]).sum())
        ambiguous |= wins*2 <= curves.shape[1]
    return dict(index=idx, shift_px=float(px[idx]), ambiguous=ambiguous,
                blur_span_px=float(max(abs(px[alternate]-px[idx]))))


def _split(region, ids, data, alpha, px):
    return {m: _pick(np.array([data.costs(a[ids], m) for a in alpha]), px)
            for m in METHODS}


def _observe(region, frames, ev, info):
    need(len(frames) == 8 and all(f.shape == (480, 640) and not f.flags.writeable
                                 for f in frames), "read_only_vga_required")
    depth = Depth.observe(region, ev)
    ids = depth.eligible
    alpha = [region.coverage(b) for b in BLUR]
    target = region.edges[region.target]
    px = region.sign*(target-target[..., ZERO, None]).mean(axis=(0, 1))
    info.update(axis=region.wall.index, eye=region.target, rows=region.y[:, 1].tolist(),
                eligible=ids.tolist(), folds=[])
    pending = []
    # Train every choice before reading any challenge brightness. Site
    # membership comes from the original hull and first-half native returns.
    for train, test in ((ids, ids), (ids[::2], ids[1::2]), (ids[1::2], ids[::2])):
        background = depth.fit(train)
        d = depth.verify(background, train, 0)
        clear = background.check_strip(region, ids)
        a, light = Data.build(region, frames[:4], background, train)
        stats = _split(region, train, a, alpha, px)
        info["folds"].append(dict(train=train.tolist(), test=test.tolist(),
                                  min_free_px=clear, train_q_px=d, train_corr=a.correlation,
                                  bg_abc=[background.a, background.b, background.c],
                                  gain=light.gain, offset=light.offset, fits=stats))
        pending.append((background, light, test))
    full = info["folds"][0]["fits"]
    for entry, (plane, light, test) in zip(info["folds"], pending, strict=True):
        entry["held_q_px"] = depth.verify(plane, test, 1)
        b, _ = Data.build(region, frames[4:], plane, test, light)
        entry["held_corr"] = b.correlation
        for method in METHODS:
            record = entry["fits"][method]
            k, fixed = record["index"], full[method]["index"]
            cost = b.costs(alpha[1][test], method)
            zero, local, applied = cost[:, ZERO], cost[:, k], cost[:, fixed]
            record.update(control=float(zero.mean()), held=float(local.mean()),
                          fixed=float(applied.mean()), wins=int((local < zero).sum()))
    info["width_changes_mm"] = {m: float(region.changes[full[m]["index"]]) for m in METHODS}


def gate(info, method):
    """Independent gates. Neither control is conditioned on the transfer score."""
    folds = info["folds"]
    base = folds[0]["fits"][method]
    need(len(folds) == 3 and abs(base["shift_px"]) >= .125, "no_resolved_change")
    for fold in folds:
        fit = fold["fits"][method]
        need(0 < fit["index"] < 2*ZERO and fit["index"] != ZERO, "edge_at_limit")
        need(not fit["ambiguous"] and fit["blur_span_px"] <= .5, "ambiguous_edge")
        need(base["shift_px"]*fit["shift_px"] > 0.
             and abs(base["shift_px"]-fit["shift_px"]) <= .5, "different_height_estimate")
        need(max(fit["held"], fit["fixed"]) < fit["control"]
             and 2*fit["wins"] > len(fold["test"]), "held_not_improved")
    return base["index"]


def discriminates(info):
    """Mechanism check, fixed before scoring. Never choose a control as output."""
    for fold in info["folds"]:
        costs = fold["fits"]
        for m in ("ramp", "shuffle"):
            if costs["transfer"]["held"] >= costs[m]["held"]:
                return False
    return True


def trials(frames, cam, base, evidence, validate):
    """Return three independent proposals after the caller's original vetoes.

    validate(model) must review the original exposure, returning a checked
    geometry or raising a numeric rejection. No rejected arm inherits another.
    """
    info = dict(methods={}, discriminates=False, complete=False)
    results = {}
    try:
        need("dims" in base and evidence is not None, "no_anchor")
        region = Region.build(cam, base)
        _observe(region, frames, evidence, info)
        info.update(discriminates=discriminates(info), complete=True)
    except measure.NUMERIC as exc:
        info["methods"] = dict.fromkeys(METHODS, str(exc)[:80] or "unsupported")
        return results, info
    for m in METHODS:
        try:
            candidate = region.model(gate(info, m))
            approved = validate(candidate)
            need(isinstance(approved, dict) and "dims" in approved
                 and approved.get("accuracy_verified") is False
                 and np.allclose(approved["corners"], candidate["corners"],
                                 atol=1.e-7, rtol=0.), "unverified_geometry")
            results[m] = approved
            info["methods"][m] = "used"
        except measure.NUMERIC as exc:
            info["methods"][m] = str(exc)[:80] or "rejected"
    return results, info


def choose(base, proposals, info):
    if "transfer" in proposals and info["discriminates"]:
        return proposals["transfer"]
    return base


def estimate(frames, cam, base, evidence, validate):
    """The diagnostic proposal or the unchanged input object on every veto."""
    models, info = trials(frames, cam, base, evidence, validate)
    return choose(base, models, info), info
