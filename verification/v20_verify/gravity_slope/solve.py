"""Three-stop gravity and optical disparity intercept, diagnostic only.

Camera x right, y down, z forward. No pose, box size or gravity prior.
The two eyes are independent vetoes, never counted as twice the support.
"""
from dataclasses import dataclass

import numpy as np


LIMIT = .10  # px, also maximum accepted offset disagreement


def _need(test, reason):
    if not test:
        raise ValueError(reason)


@dataclass(frozen=True)
class Fit:
    beta: np.ndarray
    cov: np.ndarray
    count: int
    condition: float
    rms: float

    def summary(self):
        return dict(beta=self.beta.tolist(), covariance=self.cov.tolist(), n=self.count,
                    rank=len(self.beta), condition=self.condition, rms=self.rms)


def _fit(x, y, weights, kind):
    a = x * np.sqrt(weights[:, None])
    beta, _, rank, sv = np.linalg.lstsq(a, y * np.sqrt(weights), rcond=None)
    _need(rank == x.shape[1], kind + "_rank")
    condition = float(sv[0]/sv[-1])
    _need(condition < 100., kind + "_condition")
    return beta, np.linalg.inv(a.T @ a), condition


def _sites(cam, stops):
    # Recover the integer floor_anchor address for grouping ONLY. The ray
    # below uses the actual left u, including half the observed correction.
    parts = []
    for raw in stops:
        rows = np.asarray(raw, float)
        _need(rows.ndim == 2 and rows.shape[1] == 3 and len(rows) >= 24
              and np.isfinite(rows).all(), "floor_support")
        u, v, q = rows.T
        _need(np.all((u-q >= 0.) & (u < cam["width"]) & (v >= 0.)
                     & (v < cam["height"]) & (q > max(0., cam["d_cx"]))), "floor_coordinates")
        _need(len(np.unique(np.rint(rows[:, :2]), axis=0)) == len(rows), "duplicate_floor")
        parts.append(rows)
    rows = np.vstack(parts)
    _, group = np.unique(np.rint(rows[:, :2]), axis=0, return_inverse=True)
    # One vote per physical address even if all stops saw the same patch.
    counts = np.bincount(group.ravel())
    sites = np.zeros((len(counts), 3))
    np.add.at(sites, group.ravel(), rows)
    return sites/counts[:, None]


def _rows(cam, samples):
    x, y, q = samples.T
    return np.c_[(x-cam["cx"])/cam["fx"], (y-cam["cy"])/cam["fy"],
                 np.ones(len(x))], q-cam["d_cx"]


def plane(cam, stops):
    """One or more N×3 arrays (actual left u,v, full disparity q), all px."""
    sites = _sites(cam, stops)
    rows, d = _rows(cam, sites)
    _need(np.ptp(rows[:, 0]) > .22 and np.ptp(rows[:, 1]) > .10, "narrow_floor")
    w = np.ones(len(d))
    for step in range(4):
        p, inverse, condition = _fit(rows, d, w, "floor")
        e = d - rows @ p
        sigma = max(1./64., 1.4826*np.median(abs(e-np.median(e))))
        if step < 3:
            w = np.minimum(1., 2.5*sigma/np.maximum(abs(e), 1.e-12))
    rms = float(np.sqrt(np.mean(e**2)))
    _need(p[1] > 0. and rms <= .125, "inconsistent_floor")
    # Spatial sandwich plus a one-code noise floor. This is sensitivity
    # under the model, not a measured confidence interval.
    cells = np.floor(np.rint(sites[:, :2])/64.)
    _, blocks = np.unique(cells, axis=0, return_inverse=True)
    scores = np.zeros((int(blocks.max())+1, 3))
    _need(len(scores) >= 6, "floor_regions")
    np.add.at(scores, blocks.ravel(), rows*(w*e)[:, None])
    jump = scores @ inverse
    return Fit(p, inverse/64.**2 + jump.T @ jump, len(d), condition, rms)


def vertical(cam, stops, eye=0):
    """Each stop contains one (xy, spread) per distinct measured vertical.

    In normalized rays x=a*y+k, the vanishing condition is gx-k*gz=a.
    Fit (gx,gz) with gy=1. Every edge supplies just one slope.
    """
    _need(eye in (0, 1) and len(stops) > 0, "vertical_input")
    fx, fy = cam["fx"], cam["fy"]
    votes = []
    for part in stops:
        before = len(votes)
        for points, spread in part:
            xy, s = np.asarray(points, float), np.asarray(spread, float)
            _need(xy.shape == (len(s), 2) and s.ndim == 1 and (s > 0.).all()
                  and np.isfinite(xy).all() and np.isfinite(s).all(), "line_shape")
            x, y = xy.T
            _need(np.all((x >= 0.) & (x < cam["width"]) & (y >= 0.)
                         & (y < cam["height"])), "line_coordinates")
            if len(np.unique(y)) < 12 or np.ptp(y) < 16.:
                continue
            u = (x-cam["cx"]+eye*cam["d_cx"])/fx
            v = (y-cam["cy"])/fy
            # spread supplies relative probe weights within one edge only.
            w = s**-2
            w /= w.sum()
            mid = w @ v
            dv = v-mid
            variance = w @ (dv**2)
            span = min(np.ptp(v), np.sqrt(12.*variance))
            _need(span*fy >= 16., "short_vertical")
            centre = w @ u
            slope = (w*dv) @ (u-centre)/variance
            intercept = centre-slope*mid
            rms = fx*np.sqrt(w @ ((u-intercept-slope*v)**2))
            _need(abs(slope) < 1. and rms <= .50, "crooked_vertical")
            votes.append((slope, intercept, mid, span, max(.25, rms)))
        _need(len(votes)-before >= 2, "few_verticals")
    a, k, mid, span, sigma = np.array(votes).T
    rows = np.c_[np.ones(len(k)), -k]
    normal = np.hypot(1., a*fx/fy)
    # Two effective endpoints, not 35 independent probes. Include a
    # possible per-edge shift and a common image-wide shift separately.
    z = 0.
    for _ in range(4):
        sd = np.hypot(np.sqrt(2.)*sigma*(1.-mid*z)/span, .5*z)*normal/fx
        g, cov, condition = _fit(rows, a, 1./sd**2, "vertical")
        z = g[1]
    error = (rows @ g-a)/sd
    _need(np.max(abs(error)) <= 4., "inconsistent_verticals")
    cov *= max(1., error @ error/max(1, len(k)-2))
    cov[0, 0] += (.5*z/fx)**2
    return Fit(g, cov, len(k), condition, float(np.sqrt(np.mean(error**2))))


def combine(cam, floor, lines):
    """Condition the line estimate on the independent floor roll.

    d-d_cx = A*u + B*v + C = B*(r*u + v + z) + offset
    with normalized u,v and r=A/B. Preserve the measured plane slopes.
    Propagate the floor uncertainty through z, including correlations.
    """
    (a, b, c), p = floor.beta, floor.cov
    (gx, gz), v = lines.beta, lines.cov
    r = a/b
    dr = np.array([1., -r, 0.])/b
    var = v[0, 0] + dr @ p @ dr
    discrepancy = float((r-gx)/np.sqrt(var))
    weight = v[1, 0]/var
    z = gz + weight*(r-gx)
    g = np.array([r, 1., z])
    norm = np.linalg.norm(g)
    up = -g/norm
    dz = weight*dr
    line_grad = np.array([-weight, 1.])

    def sensitivity(df, dl):
        return float(np.sqrt(max(0., df @ p @ df + dl @ v @ dl)))

    offset_sd = sensitivity(np.array([0., -z, 1.])-b*dz, -b*line_grad)
    relative = sensitivity(-np.array([0., 1./b, 0.])-(r*dr+z*dz)/norm**2,
                           -z*line_grad/norm**2)
    return dict(up=up.tolist(), height_mm=float(cam["fx"]*cam["baseline_mm"]/(b*norm)),
                offset_px=float(c-b*z), sigma_px=offset_sd, sigma_height_rel=relative,
                roll_zscore=discrepancy, gx=float(r), gz=float(z))


def _gate(m, reference, b):
    _need(abs(m["roll_zscore"]) <= 3., "roll_conflict")
    _need(m["up"][1] < -.72 and abs(m["up"][0]) < .25, "not_ground")
    _need(abs(m["offset_px"]) <= .75, "offset_outside_tube")
    _need(m["sigma_px"] <= LIMIT, "weak_offset")
    _need(m["sigma_height_rel"] <= .0025, "weak_height")
    _need(abs(m["offset_px"]-reference["offset_px"]) <= LIMIT, "offset_drift")
    _need(abs(m["height_mm"]/reference["height_mm"]-1.) <= .0025, "height_drift")
    _need(b*np.hypot(m["gx"]-reference["gx"], m["gz"]-reference["gz"]) <= LIMIT,
          "direction_drift")


def _regions(cam, stops, reference, record):
    # A tilt, moving camera, or stop-dependent intercept can average to zero.
    # Check each stop against the frozen training plane in both spatial axes.
    record["regions_px"] = []
    record["stop_planes"] = []
    for raw in stops:
        record["stop_planes"].append(plane(cam, [raw]).summary())
        sites = _sites(cam, [raw])
        rows, d = _rows(cam, sites)
        err = d-rows @ reference.beta
        values = []
        for key in np.rint(sites[:, :2]).T:
            side = key > np.median(key)
            for mask in (side, ~side):
                _need(mask.sum() >= 12, "one_sided_floor")
                values.append(float(err[mask].mean()))
        record["regions_px"].append(values)
        _need(np.sqrt(np.mean(err**2)) <= .125 and max(map(abs, values)) <= LIMIT
              and max(values)-min(values) <= LIMIT, "regional_drift")


def solve(cam, floor, lines):
    """Return a frozen training estimate only after every independent veto.

    floor[half][stop] = N×3 measured left u,v,q (px, q includes d_cx).
    lines[half][stop][eye] = [(xy_px, spread), ...] for distinct verticals.
    half 0/1 = first/last four, stop 0..2, eye 0/1 = left/right.
    Require caller-side texture, peak uniqueness, native support, and
    identity checks. This routine never sees source images or LIVE frames.
    """
    checks = {}
    label = "inputs"
    result = dict(candidate=None, checks=checks, diagnostic_only=True,
                  metric_authorized=False, publishable=False)
    try:
        _need(all(np.isfinite(cam[k]) for k in ("cx", "cy", "d_cx"))
              and all(0. < cam[k] < np.inf for k in ("fx", "fy", "width", "height",
                                                      "baseline_mm")), "camera")
        _need(len(floor) == len(lines) == 2 and all(len(floor[h]) == len(lines[h]) == 3
              and all(len(pair) == 2 for pair in lines[h]) for h in range(2)), "split_shape")
        reference = base = None
        for h, name in enumerate(("train", "held")):
            label = name
            sites = _sites(cam, floor[h])
            parity = np.sum(np.rint(sites[:, :2]).astype(int)//32, axis=1) % 2
            all_stops = [0, 1, 2]
            folds = [("", all_stops, [sites])]
            for i in all_stops:
                keep = [j for j in all_stops if j != i]
                folds.append(("_drop"+str(i), keep, [floor[h][j] for j in keep]))
            for i in (0, 1):
                folds.append(("_parity"+str(i), all_stops, [sites[parity == i]]))
            for suffix, keep, subset in folds:
                label = name+suffix
                record = checks[label] = {}
                p = plane(cam, subset)
                record["floor"] = p.summary()
                trials = []
                for eye, key in enumerate(("left", "right")):
                    v = vertical(cam, [lines[h][j][eye] for j in keep], eye)
                    m = combine(cam, p, v)
                    record[key] = dict(lines=v.summary(), estimate=m)
                    trials.append(m)
                if reference is None:
                    reference, base = trials[0], p
                for m in trials:
                    _gate(m, reference, base.beta[1])
                if not suffix:
                    _regions(cam, floor[h], base, record)
        result.update(reason="ok", candidate=reference)
    except (ValueError, TypeError, KeyError, IndexError, ArithmeticError,
            np.linalg.LinAlgError) as exc:
        result.update(reason=str(exc)[:80], failed_at=label)
    return result
