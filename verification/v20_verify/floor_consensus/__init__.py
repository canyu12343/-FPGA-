"""Experimental E99 floor estimate, never selected by the station.

Check spatial extrapolation *within each time slot* before applying the
unchanged temporal veto. A tile containing any seed support cannot be
removed. All untouched pixels keep the original dynamic native weights.
"""
from dataclasses import dataclass

import numpy as np

from geometry_v11 import field_support, panels
from geometry_v11.optics import native, support
from geometry_v11.panels import need
from geometry_v11.v20.reentry import ground


@dataclass
class _Field:
    rows: np.ndarray
    x: np.ndarray
    y: np.ndarray
    tile: np.ndarray
    w: int
    h: int
    fb: float

    def predict(self, plane):
        return self.rows[:, 0]*plane[0] + self.rows[:, 1]*plane[1] + plane[2]

    def inliers(self, plane):
        z = self.predict(plane)
        return (abs(self.rows[:, 2]-z) < self.rows[:, 3]) & field_support.measurable(z, self.fb)

    def plausible(self, plane, full):
        norm = np.linalg.norm(plane)
        return (plane[1] > .45*norm and plane[2] > .04*norm and abs(plane[0]) < .45*norm
                and (not full or self.fb/4500. < norm < self.fb/60.))

    def coverage(self, good, full):
        cells = len(np.unique(self.tile[good]))
        need(cells >= 50 and np.ptp(self.x[good]) > self.w*.42
             and np.ptp(self.y[good]) > self.h*.19
             and len(np.unique(self.tile[good & (self.y > self.h*.55)])) >= 30,
             "partial_floor")
        if full:
            need((np.histogram(self.x[good], 6, (0, self.w))[0] >= 4).sum() >= 4,
                 "no_horizontal_span")
        return cells


def _field(ev, slot, cam):
    fb = cam["fx"]*cam["baseline_mm"]
    h, w = ev.med.shape[1:]
    q = ev.med[slot].astype(float)/64. - cam["d_cx"]
    y, x = np.nonzero(ev.pairs[slot] & field_support.measurable(q, fb))
    need(len(x) >= 120, "too_few_floor_returns")
    z = q[y, x]
    band = np.clip(.013*z, .12, .50)
    tile = (y//12)*((w+11)//12)+x//12
    region = .65 + .6*(y > h*.55) + .2*(abs(x-cam["cx"]) > w*.33)
    rows = np.column_stack(((x-cam["cx"])/cam["fx"], (y-cam["cy"])/cam["fy"],
                            z, band, tile, region))
    return _Field(rows, x, y, tile, w, h, fb)


def _refine(rows, start):
    plane = start
    for _ in range(8):
        gram, rhs = native.equations(rows, plane)
        need(np.linalg.cond(gram) < 1.e5, "floor_ill_conditioned")
        proposal = np.linalg.solve(gram, rhs)
        change = np.linalg.norm(proposal-plane)
        plane = proposal
        if change < 1.e-4:
            break
    return plane


def _opposed(field, seed, proposal):
    """Test newly acquired tiles against the complementary part of this slot.

    Withhold the upper half as one sector, and each pair of lower horizontal
    coverage bins as one sector. Assign whole tiles, never individual rays,
    to sectors. Losing the upper sector leaves the complete lower footprint.
    Losing a lower sector leaves four of the original six horizontal bins.

    Only a unanimous, signed contradiction can disqualify a tile. Require
    both the original start and the withheld-sector prediction to contradict
    it. Even one compatible raw vote in the tile protects the entire tile.
    """
    rows, tile = field.rows, field.tile
    z, band = rows[:, 2], rows[:, 3]
    shift = field.predict(proposal-seed)
    # Only large extrapolation into a previously unsupported tile can
    # trigger a challenge. This branch never uses a temporal split error.
    empty = np.zeros(len(tile), dtype=bool)
    changed = abs(shift) > band
    if not changed.any():
        return empty
    promoted = changed & field.inliers(proposal)
    if not promoted.any():
        return empty
    size = int(tile.max())+1

    def unanimous(above, below, index):
        return ((np.bincount(index[~above], minlength=size) == 0)
                | (np.bincount(index[~below], minlength=size) == 0))

    delta = z-field.predict(seed)
    opposed = unanimous(delta > band, delta < -band, tile)
    promoted &= opposed[tile]
    if not promoted.any():
        return empty
    cols = (field.w+11)//12
    ty, tx = np.divmod(tile, cols)
    sector = np.where(ty*12 < field.h//2, 0, 1+tx*3//cols)
    dropped = np.zeros(size, dtype=bool)
    for group in np.unique(sector[promoted]):
        inside = sector == group
        outside = ~inside
        if outside.sum() < 120:
            continue
        try:
            other = _refine(rows[outside], seed)
            if not field.plausible(other, True):
                continue
            field.coverage(outside & field.inliers(other), True)
        except panels.Rejected as err:
            if str(err) in ("floor_ill_conditioned", "partial_floor", "no_horizontal_span"):
                # A weak complement has no authority to remove a sector.
                continue
            raise
        held = field.predict(other)[inside]
        err = z[inside]-held
        offset = delta[inside]
        tol = band[inside]
        visible = field_support.measurable(held, field.fb)
        above = (err > tol) & (offset > tol) & visible
        below = (err < -tol) & (offset < -tol) & visible
        oppose = unanimous(above, below, tile[inside])
        ids = tile[promoted & inside]
        dropped[ids] = oppose[ids]
    return dropped[tile]


def _estimate(field, seed, slot, corners, log):
    proposal = _refine(field.rows, seed)
    drop = _opposed(field, seed, proposal)
    plane = proposal
    if drop.any():
        # An invalid starting geometry cannot be rehabilitated by trimming.
        need(field.plausible(proposal, not slot), "wall_or_ceiling")
        field.coverage(field.inliers(proposal), not slot)
        need((~drop).sum() >= 120, "too_few_floor_returns")
        plane = _refine(field.rows[~drop], seed)
    need(field.plausible(plane, not slot), "wall_or_ceiling")
    good = field.inliers(plane)
    cells = field.coverage(good, not slot)
    if drop.any():
        field.coverage(good & ~drop, not slot)
    excluded = np.unique(field.tile[drop])
    if log is not None:
        log[f"slot{slot}_excluded_tiles"] = len(excluded)
        log[f"slot{slot}_excluded_rays"] = int(drop.sum())
        log[f"slot{slot}_delta_px"] = float(np.max(abs(corners@(plane-proposal))))
    return plane, good, cells, excluded


def _temporal_disputes(evidence, excluded, cam, limit, halves, crossing):
    """Spatial disagreement is not an excuse to discard measured motion.

    This final veto is downstream of both independent fits. At exactly the
    same native addresses, three or more votes must agree in sign, exceed
    the split limit and outnumber all other paired addresses in that tile.
    Three is the existing minimum mass of one supported 12x12 tile. Also
    catch two measured planes rotating past one another, where the pooled
    plane can lie between both and hide their disagreement. Outside trimmed
    tiles this requires each measurement to support its own fitted plane.
    """
    if not len(excluded) and not crossing:
        return 0
    h, w = evidence.med.shape[1:]
    cols = (w+11)//12
    dropped = np.zeros(((h+11)//12, cols), bool)
    dropped.ravel()[excluded] = True
    check = dropped.repeat(12, axis=0).repeat(12, axis=1)[:h, :w]
    if crossing:
        check[h//2:] = True
    check &= evidence.pairs[1]
    check &= evidence.pairs[2]
    y, x = np.nonzero(check)
    fb = cam["fx"]*cam["baseline_mm"]
    a = evidence.med[1, y, x].astype(float)/64. - cam["d_cx"]
    b = evidence.med[2, y, x].astype(float)/64. - cam["d_cx"]
    valid = field_support.measurable(a, fb) & field_support.measurable(b, fb)
    tile = y//12*cols + x//12
    trimmed = dropped.ravel()[tile]
    positive, negative = trimmed, trimmed
    if crossing:
        u, v = (x-cam["cx"])/cam["fx"], (y-cam["cy"])/cam["fy"]
        first, last = [u*p[0]+v*p[1]+p[2] for p in halves]
        measured = ((y >= h*.5) & field_support.measurable(first, fb)
                    & field_support.measurable(last, fb)
                    & (abs(first-a) < np.clip(.013*a, .12, .50))
                    & (abs(last-b) < np.clip(.013*b, .12, .50)))
        valid &= trimmed | measured
        positive = trimmed | (first-last > limit)
        negative = trimmed | (last-first > limit)
    count = np.bincount(tile[valid])
    pos = np.bincount(tile[valid & positive & (a-b > limit)], minlength=len(count))
    neg = np.bincount(tile[valid & negative & (b-a > limit)], minlength=len(count))
    direction = np.maximum(pos, neg)
    return int(((direction >= 3) & (2*direction > count)).sum())


def _fit(evidence, cam, motion, provider, log):
    need(0. <= motion <= 1., "moved_surface")
    h, w = evidence.med.shape[1:]
    corners = panels.rays(np.array([[a, b] for a in (0., w-1.)
                                   for b in (h*.5, h-1.)]), cam)
    halves, excluded = [], []
    for slot in (1, 2):
        seed = support.seed(evidence, slot, cam, numeric=provider)
        half, _, _, removed = _estimate(_field(evidence, slot, cam), seed, slot, corners, log)
        halves.append(half)
        excluded.append(removed)
    seed = (halves[0]+halves[1])*.5
    field = _field(evidence, 0, cam)
    plane, good, cells, removed = _estimate(field, seed, 0, corners, log)
    excluded.append(removed)
    u, v, z, _ = provider.sample(evidence, 0, cam)
    prediction = panels.rays(np.column_stack((u, v)), cam)@plane
    eligible = field_support.measurable(prediction, field.fb)
    supported = eligible & (abs(z-prediction) < np.clip(.013*z, .12, .50))
    need(supported.sum() >= max(50, eligible.sum()*.12), "weak_floor_consensus")
    residual = (field.rows[:, 2]-field.predict(plane))[good]
    sigma = max(1./64., 1.4826*float(np.median(abs(residual-np.median(residual)))))
    error = [float(np.max(abs(corners@(p-plane)))) for p in halves]
    limit = max(.50, 3.*sigma)
    half_delta = float(np.max(abs(corners@(halves[0]-halves[1]))))
    if log is not None:
        log.update(limit_px=limit, max_error_px=max(error),
                   half_gap_px=.5*half_delta,
                   center_drift_px=float(np.max(abs(corners@(plane-seed)))))
    need(max(error) <= limit, "inconsistent_floor")
    disputes = _temporal_disputes(evidence, np.concatenate(excluded), cam, limit, halves,
                                  half_delta > limit)
    if log is not None:
        log["disputed_tiles"] = disputes
    need(not disputes, "inconsistent_floor")
    norm = np.linalg.norm(plane)
    stats = dict(height_mm=float(field.fb/norm), down_deg=float(np.rad2deg(np.arcsin(plane[2]/norm))),
                 normal=(-plane/norm).tolist(), cells=cells, sigma_px=sigma,
                 split_error_px=error, motion=float(motion))
    return native.Chart((stats["normal"], stats["height_mm"]), cam), stats


def fit(evidence, cam, motion, *, numeric=None):
    """Same call signature and output as local.ground.fit."""
    return _fit(evidence, cam, motion, ground if numeric is None else numeric, None)


def fit_with_log(evidence, cam, motion, log, *, numeric=None):
    """Private A/B hook. No evidence, coordinates or intermediate planes escape."""
    log.clear()
    try:
        result = _fit(evidence, cam, motion, ground if numeric is None else numeric, log)
    except ValueError as err:
        log["reason"] = str(err)[:64]
        raise
    log["reason"] = "ok"
    return result
