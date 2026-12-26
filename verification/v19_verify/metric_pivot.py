"""Experimental two-front protocol. The operator rotates the same object in place.

Only one confirmed, paired action is supported. Nothing is saved across
objects. No inventory, fixed dimension, distance tier, hint or turn angle
is supplied to a fitter. The ordinary turn.pair vetoes are mandatory.
"""
from dataclasses import dataclass

import cv2
import numpy as np

from geometry_v11 import burst, measure, panels, turn, visible
from geometry_v11.optics import native, support
from geometry_v11.panels import need
from geometry_v11.studio import tracking
from udp_contest_v9 import reliable


@dataclass
class Front:
    chart: object
    x: np.ndarray
    y: np.ndarray
    d: np.ndarray
    rise: np.ndarray
    col: np.ndarray
    row: np.ndarray

    @classmethod
    def acquire(cls, frames, cam):
        need(len(frames) == 8, "incomplete_window")
        motion = burst.check([(f["raw_left"].copy(), f["raw_right"].copy()) for f in frames])
        need(motion <= 1., "moved_surface")
        ev = native.Evidence(frames)
        chart, _ = support.fit(ev, cam, motion)
        q, stable = ev.observed
        row, col = np.nonzero(stable & (q > 0) & (q < 6144))
        x, y, d = chart.chart(np.c_[col, row], q[row, col]/64.)
        gap = d*chart.h/chart.B
        rise = gap-y
        elevated = (rise > 7.) & (rise < 1.5*gap) & (d > 4.3)
        mask = np.zeros(q.shape, "u1")
        mask[row[elevated], col[elevated]] = 1
        # Dilated samples never become measurements.
        _, tags, stats, _ = cv2.connectedComponentsWithStats(cv2.dilate(mask, np.ones((3,3),"u1")))
        chosen = np.flatnonzero((stats[1:, 2] >= 8) & (stats[1:, 3] >= 8) &
                               (stats[1:, 4] >= 64))+1
        need(len(chosen) == 1, "nonunique_surface")
        keep = elevated & (tags[row, col] == chosen[0])
        need(keep.sum() >= 64, "sparse_observable_patch")
        return cls(chart, *(arr[keep] for arr in (x, y, d, rise, col, row)))

    def center(self):
        # Both captures use their own measured patch. The uppermost rays
        # may be on a sloping lid, and are excluded from the depth patch.
        level = self.rise*self.chart.B/self.d
        high = np.percentile(level, 98.)
        l, r = np.percentile(self.x, (6., 94.))
        base = (level < .75*high) & (self.x >= l) & (self.x <= r)
        need(base.sum() >= 48, "few_interiors")
        return base

    def hint(self, frames):
        # The analytic harness has no FPGA locator. Provide a common,
        # image-only bounding proposal to the existing paired panel code.
        mask = self.center()
        u, v = self.col[mask], self.row[mask]
        q = frames[-1]["disp_q"][v, u]
        q = q[(q > 0) & (q < 6144)]
        need(q.size >= 24, "no_interior_seed")
        chart = self.chart
        return dict(x0=int(u.min()), x1=int(u.max()), y0=int(v.min()), y1=int(v.max()),
                    z_mm=float(chart.F*chart.B/(np.median(q)/64.-chart.cam["d_cx"])))

    def extent(self):
        x0, x1 = np.percentile(self.x, (.2, 99.8))
        top = np.percentile(self.y, .2)
        return x0, x1, top


def previous(front, frames, identity):
    """Geometric part of studio.inspection.face8, given a Q6 component."""
    seed, cam = front.hint(frames), front.chart.cam
    items = [tracking.fit(measure.planes(f), cam, seed)[0] for f in frames]
    complete = [a for a in items if a]
    need(len(complete) >= 5, "insufficient_views")
    best = max(complete, key=lambda x: sum(tracking.agree(x, y) for y in complete))
    fits = [v for v in items[:-1] if tracking.agree(best, v)]
    need(len(fits) >= 5, "unstable_edges")
    last = items[-1]
    if not tracking.agree(best, last):
        last = tracking.refit(measure.planes(frames[-1]), cam, best, seed)
        need(tracking.agree(best, last), "last_unsupported")
    fits.append(last)
    dims = np.asarray([r["observed"] for r in fits])
    need(np.max(np.ptp(dims, axis=0)/np.median(dims, 0)) < .035, "unstable_edges")
    pose = turn.stable(fits, identity, cam)
    turn.interval(pose, cam)
    return pose


def front_plane(front, data, interior):
    """Width-independent depth on an explicitly frontal placement.

    A tilt larger than the depth residual can explain is not silently
    forced to be frontal. Each quadrant must support the same surface.
    """
    q, conf = data[2:]
    chart = front.chart
    v, u = front.row[interior], front.col[interior]
    good = reliable(q[v, u], conf[v, u]) & ((conf[v, u] & 192) == 192)
    need(good.sum() >= 32, "sparse_front")
    v, u = v[good], u[good]
    x, y, d = chart.chart(np.c_[u, v], q[v, u]/64.)
    central = np.median(d)
    noise = max(1./64., float(1.4826*np.median(abs(d-central))))
    need(noise < .28, "slanted_or_noisy")
    sector = (x >= np.median(x))+2*(y >= np.median(y))
    cells = np.bincount(sector, minlength=4)
    need(cells.min() >= 4, "missing_quadrant")
    medians = np.array([np.median(d[sector == i]) for i in range(4)])
    need(np.ptp(medians) <= max(4./64., noise), "tilted_front")
    need((abs(d-central) <= max(.35, 3.*noise)).mean() > .85, "mixed_front")
    return float(np.median(medians)), noise


def maxima_subpixel(derivative, sign, positions, anchor):
    """Locate a slope maximum by its two neighbours in the original scan.

    This uses the local gradient peak rather than an integral of both it
    and a nearby printed mark. An endpoint, clipped peak or flat trace
    cannot contribute a coordinate.
    """
    data = derivative*sign
    ids = np.arange(len(positions))
    valid = ((ids > 0) & (ids < len(ids)-1) & (abs(positions-positions[anchor]) <= 2.))
    score = data*np.exp(-.5*((positions-positions[anchor])/2.)**2)
    best = np.argmax(np.where(valid, score, -np.inf), axis=-1)
    values = np.take_along_axis(data, best[..., None]+np.arange(-1, 2), axis=-1)
    a, b, c = np.moveaxis(values, -1, 0)
    denom = b-.5*(a+c)
    step = .25*(c-a)/np.maximum(1.e-8, denom)
    pitch = positions[1]-positions[0]
    valid = (b > 8.) & (denom > 1.e-8) & (abs(step) <= .5)
    return positions[best]+step*pitch, valid


def edge(chart, eyes, d, samples, expected, horizontal, outside, *, peak=False):
    """Matched polarity across the two eyes; one contour line per window."""
    values = expected+np.arange(-14., 14.01, .5)
    u, v = (samples[:, None], values) if horizontal else (values, samples[:, None])
    pixels = []
    for i, im in enumerate(eyes):
        raw, inside = chart.sample(im, u, v, d, i)
        need(inside.mean() > .75, "cropped_view")
        pixels.append(raw)
    signals = np.stack(pixels)
    deriv = signals[..., 4:]-signals[..., :-4]
    contrast = np.median(deriv, axis=1)
    same = contrast[0]*contrast[1] > 0.
    weight = np.minimum(abs(contrast[0]), abs(contrast[1]))*same
    loc = values[2:-2]
    # A front-to-lid seam need not be the outer contour. Keep the first
    # dark/light step bordering the background, never an interior stripe.
    maxima = ((weight >= np.roll(weight, 1)) & (weight >= np.roll(weight, -1)) &
              (weight >= 8.) & (abs(loc-expected) < 11.))
    feasible = np.flatnonzero(maxima)
    need(len(feasible) > 0, "missing_shared_transition")
    distances = (loc[feasible]-expected)*outside
    chosen = feasible[np.argmax(np.minimum(1., weight[feasible]/18.)*
                                np.exp(-.5*((distances-2.)/4.)**2))]
    sign = np.sign(contrast[:, chosen])[:, None, None]
    if peak:
        centers, good = maxima_subpixel(deriv, sign, loc, chosen)
    else:
        mass = np.maximum(0., np.diff(signals)*sign)
        centers = np.full(signals.shape[:2], loc[chosen])
        positions = values[:-1]+.25
        for _ in range(4):
            w = mass*np.clip(3.-abs(positions-centers[..., None]), 0., 1.)
            centers = (w@positions)/np.maximum(.1, w.sum(axis=-1))
        good = w.sum(axis=-1) > 8.
    good &= abs(centers-loc[chosen]) < 2.
    together = good.all(0)
    need(together.mean() >= .62, "fragmented_outline")
    row = centers[:, together]
    median = np.median(row, axis=1)
    need(abs(median[0]-median[1]) <= 1.5 and
         np.median(abs(row-median[:, None]), axis=1).max() < .55, "unpaired_outline")
    return float(median.mean())


def explicit(front, data, interior, extent, *, peak=False):
    """The frontal plane supplies range. Only the four real optical edges set spans."""
    chart = front.chart
    d, sigma = front_plane(front, data, interior)
    scale = chart.B/d
    bottom = chart.h/scale
    l, r, upper = extent
    x = l+(r-l)*np.linspace(.18, .82, 33)
    y = upper+(bottom-upper)*np.linspace(.26, .77, 33)
    left = edge(chart, data[:2], d, y, l, False, -1., peak=peak)
    right = edge(chart, data[:2], d, y, r, False, 1., peak=peak)
    top = edge(chart, data[:2], d, x, upper, True, -1., peak=peak)
    base = edge(chart, data[:2], d, x, bottom, True, 1., peak=peak)
    need(min(right-left, base-top) >= 17. and abs(base-bottom) < 4., "uncertain_contact")
    rays = np.array([[left, top], [right, top], [right, base], [left, base]])
    c = scale*(rays@np.stack([chart.u, -chart.n])+chart.F*chart.t)
    for eye in (0, 1):
        uv = panels.project(c, chart.cam, eye)
        need((uv >= 4.).all() and (uv < np.array([636., 476.])).all(), "clipped_panel")
    patch = dict(n=chart.t, corners=c, offset=scale*chart.F, sig=sigma, scale=scale)
    exterior = visible.exterior(patch, chart.cam, *data[2:])
    need(sum(side["farther"] > .25 for side in exterior) >= 2, "unknown_exterior")
    need(sum(side["inside"] > .20 for side in exterior) >= 3, "sparse_perimeter")
    need(max(side["continues"] for side in exterior) < .5, "printed_rectangle")
    return dict(corners=c, observed=[scale*(right-left), scale*(base-top)])


def take(front, frames, identity, audit, *, peak=False):
    interior, extent = front.center(), front.extent()
    fitted, errors = [], []
    for frame in frames:
        try:
            fitted.append(explicit(front, measure.planes(frame), interior, extent, peak=peak))
        except measure.NUMERIC as exc:
            errors.append(str(exc)[:56])
            fitted.append(None)
    audit.update(reasons=errors, count=len(frames)-len(errors))
    need(fitted[-1] is not None and len(errors) <= 2, "missing_front_consensus")
    accepted = [item for item in fitted if item]
    dims = np.array([item["observed"] for item in accepted])
    need(np.max(np.ptp(dims, axis=0)/np.median(dims, 0)) < .035, "unstable_edges")
    cam = front.chart.cam
    pose = turn.stable(accepted, identity, cam)
    turn.interval(pose, cam)
    return pose


def pair(first, second, cam, *, confirmed=False):
    """The same marker must support the same center in both observations."""
    result = turn.pair(first, second, cam, same_upright_adjacent=confirmed)
    h = float(result["box"]["dims"][2])
    _, shift, _ = turn.vertical(first, second["span"], cam)
    reverse = turn.corners(first, second["span"], h, shift)
    difference = np.asarray(result["box"]["xyz"])-reverse.mean(0)
    front = np.asarray(first["n"])
    axis = np.asarray(first["u"])
    scale = max(first["scale"], second["scale"])
    disparity = cam["baseline_mm"]/scale
    # Horizontal agreement is limited by edge localization. Range is less
    # precise and must propagate the angular disparity resolution instead.
    side = abs(float(difference@axis))
    normal = abs(float(difference@front))
    need(side <= 4.*scale, "different_marker")
    need(normal <= 3.*scale + .12*cam["fx"]*scale/disparity, "different_range")
    return dict(result, marker_mm=side, range_delta_mm=normal)


def coupled(first, second, cam, *, confirmed=False):
    """Estimate three extents and a common centre from two measured faces.

    For each silhouette ray, a screen line backprojects to a plane through
    the eye. Its intersection with the corresponding cuboid edge is a
    linear constraint on the common centre and spans. Each observed Q6
    face adds one independent normal-distance constraint. No pose can be
    used until the ordinary identity, adjacency and contact checks pass.
    """
    certified = pair(first, second, cam, confirmed=confirmed)
    reference = certified["box"]
    proposed = np.r_[reference["xyz"], first["span"], second["span"], reference["dims"][2]]
    observers = (np.zeros(3), np.array([cam["baseline_mm"], 0., 0.]))
    a, b, sigma, optics, clouds = [], [], [], [], []
    for k, view in enumerate((first, second)):
        mid, u, v, n = [np.asarray(view[key]) for key in ("xyz", "u", "v", "n")]
        # The physical centre of this front is translated along the normal
        # only. Its apparent centre may have shifted along the vertical.
        point = np.zeros((3, 6))
        point[:, :3] = np.eye(3)
        point[:, 4-k] = -.5*n
        fb = cam["fx"]*cam["baseline_mm"]
        distance = mid@n
        need(distance > 0., "invalid_front_distance")
        a.append(n@point)
        b.append(distance)
        sigma.append(.12*distance**2/fb)
        clouds.append((n, point, distance))
        for eye in observers:
            delta = mid-eye
            depth = delta@n
            need(depth > 0., "invalid_right_distance")
            for axis, field, column in ((u, "span", 3+k), (v, "rise", 5)):
                for sign in (-1., 1.):
                    apparent = (delta@axis+.5*sign*view[field])/depth
                    normal = axis-apparent*n
                    end = point.copy()
                    end[:, column] += .5*sign*axis
                    hidden = field == "rise" and sign*(delta@v) < -.5*view[field]
                    if hidden:
                        end[:, 4-k] += n
                    a.append(normal@end)
                    b.append(normal@eye)
                    # The two eyes share a summary edge extracted from the
                    # same observation. Keep its combined information fixed.
                    sigma.append(.5*np.sqrt(2.)*depth/cam["fx"])
                    optics.append((normal, end, eye, n))
    design, target, scale = np.array(a), np.array(b), np.array(sigma)
    weights = 1./scale
    for _ in range(4):
        result, _, rank, _ = np.linalg.lstsq(design*weights[:, None], target*weights, rcond=None)
        need(rank == 6, "ambiguous_turn")
        residual = (design@result-target)/scale
        weights = 1./(scale*np.sqrt(np.hypot(1., residual)))
    def image_error(state, row):
        ray = row[1]@state-row[2]
        need(ray@row[3] > 0., "turn_behind_camera")
        return float((ray@row[0])*cam["fx"]/(ray@row[3]))
    def q_error(state, row):
        depth = row[0]@(row[1]@state)
        need(depth > 0., "invalid_depth")
        return float(fb*(1./depth-1./row[2]))
    def cost(state):
        return np.hypot(1., (design@state-target)/scale).sum()
    delta = max(abs(image_error(result, row)) for row in optics)
    native = max(abs(q_error(result, row)) for row in clouds)
    need(delta <= 1. and native <= .28, "turn_reprojection_conflict")
    need(np.all(result[3:] > 0.) and max(abs(np.log(result[3:]/proposed[3:]))) <= np.log(1.08),
         "turn_size_conflict")
    need(cost(result) <= cost(proposed)+1.e-9, "no_turn_improvement")
    shapes = []
    for i, view in enumerate((first, second)):
        # The measured orientation remains fixed. Both poses have to
        # project wholly into both eyes using the same new extents.
        record = dict(view, span=float(result[3+i]))
        vertices = turn.corners(record, result[4-i], result[5], 0.)
        vertices += result[:3]-vertices.mean(0)
        shapes.append(measure.geometry(result[3:], vertices, cam, result[:3]))
    return dict(box=shapes[1], optical_px=delta, native_px=native, supported=True)
