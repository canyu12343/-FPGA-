"""Thin visible lid as an inequality, even if neither rim can be isolated.

This experimental observation has no station dependency. A single optical
transition is *not* assigned to the nearer or the farther edge. Its camera
ray may hit any point over the rigid footprint. The first and last allowable
hits supply lower and upper elevations, conditional on the footprint.
"""
import numpy as np

from geometry_v11.joint import lines
from geometry_v11.panels import need


def intersect(pose, x, y):
    """Intersect rays with the two pairs of vertical planes, not with the lid.

    x and y each have shape (2,N). A valid ray has a non-empty positive
    depth interval through the footprint. Both returned heights are relative
    to the proposed roof. No fitted wall pixel, label or absolute height prior
    is supplied here.
    """
    cam = pose.cam
    center = np.array([[cam["cx"]], [cam["cx"]-cam["d_cx"]]])
    ray = np.stack([(x-center)/cam["fx"], (y-cam["cy"])/cam["fy"], np.ones_like(x)], axis=-1)
    cameras = np.array([[0., 0., 0.], [cam["baseline_mm"], 0., 0.]])
    ref = (cameras-pose.points()[0])@pose.axes.T
    v = ray@pose.axes.T
    inside = ((ref[:, 1:] >= 0.) & (ref[:, 1:] <= pose.side[1:]))[:, None, :]
    parallel = abs(v[:, :, 1:]) < 1.e-9
    divisor = np.where(parallel, 1., v[:, :, 1:])
    a = -ref[:, None, 1:]/divisor
    b = (pose.side[1:]-ref[:, None, 1:])/divisor
    enter = np.max(np.where(parallel, -np.inf, np.minimum(a, b)), axis=-1)
    leave = np.min(np.where(parallel, +np.inf, np.maximum(a, b)), axis=-1)
    good = ~np.any(parallel & ~inside, axis=-1)
    good &= (leave >= enter) & (enter > 0.) & np.isfinite(leave)
    first = ref[:, :1]+np.where(good, enter, 0.)*v[:, :, 0]-pose.side[0]
    last = ref[:, :1]+np.where(good, leave, 0.)*v[:, :, 0]-pose.side[0]
    return np.minimum(first, last), np.maximum(first, last), good


def _extent(poly, x):
    """Screen y interval of the roof polygon in each integer column."""
    a = poly[:, :, None, :]
    b = np.roll(a, -1, axis=1)
    den = b[..., 0]-a[..., 0]
    f = (x[:, None]-a[..., 0])/np.where(abs(den) > 1.e-8, den, 1.)
    valid = (abs(den) > 1.e-8) & (f >= -1.e-7) & (f <= 1.+1.e-7)
    rows = a[..., 1]+f*(b[..., 1]-a[..., 1])
    lo = np.min(np.where(valid, rows, np.inf), axis=1)
    hi = np.max(np.where(valid, rows, -np.inf), axis=1)
    return lo, hi


def sections(pose):
    """Pair corresponding roof midpoints, rounding only native sensor indices."""
    points, cam = pose.points(), pose.cam
    need(lines.facing(points, cam)[1, 0], "no_visible_top")
    poly = lines.projection(points, cam)[:, [1, 3, 7, 5]]
    a, b = np.min(poly[:, :, 0], axis=1), np.max(poly[:, :, 0], axis=1)
    need((b-a).min() > 18., "short_silhouette")
    u = np.linspace(.09, .91, min(96, int(.82*(b-a).min())))
    requested = a[:, None]+(b-a)[:, None]*u
    x = np.rint(requested).astype(int)
    lo, hi = _extent(poly, x)
    need(np.isfinite([lo, hi]).all(), "outside_lid")
    ray = np.c_[(x[0]-cam["cx"])/cam["fx"], (.5*(lo[0]+hi[0])-cam["cy"])/cam["fy"],
                np.ones(len(u))]
    den = ray@pose.axes[0]
    need(np.min(abs(den)) > .001, "unstable_projective_horizon")
    depth = (points[1]@pose.axes[0])/den
    need(np.min(depth) > 0., "negative_lid_depth")
    x[1] = np.rint(x[0]-cam["fx"]*cam["baseline_mm"]/depth-cam["d_cx"]).astype(int)
    lo, hi = _extent(poly, x)
    need(np.isfinite([lo, hi]).all(), "unpaired_lid")
    return x, lo, hi


def positions(eyes, x, lo, hi):
    """One dominant transition on each side. Use the true sensor rows."""
    center = .5*(lo+hi)
    y = np.rint(center).astype(int)[..., None]+np.arange(-9, 10)
    h, w = eyes[0].shape
    inside = ((x >= 2) & (x < w-2) & (y[..., 0] >= 2) & (y[..., -1] < h-2))
    signal = np.stack([frame[ys.clip(0, h-1), xs[:, None].clip(0, w-1)]
                       for frame, xs, ys in zip(eyes, x, y, strict=True)]).astype(float)
    derivative = signal[..., 2:]-signal[..., :-2]
    samples = y[..., 1:-1]
    margin = (samples >= lo[..., None]-4.) & (samples <= hi[..., None]+4.)
    pick = np.argmax(abs(derivative)*margin, -1)
    strongest = np.take_along_axis(derivative, pick[..., None], axis=-1)[..., 0]
    estimate = np.take_along_axis(samples, pick[..., None], axis=-1)[..., 0]
    signs = np.sign(strongest)
    mass = np.maximum(0., np.diff(signal)*signs[..., None])
    locations = y[..., :-1]+.5
    for _ in range(3):
        weights = mass*np.clip(3.-abs(locations-estimate[..., None]), 0., 1.)
        estimate = np.sum(weights*locations, axis=-1)/np.maximum(.1, np.sum(weights, axis=-1))
    competing = np.maximum(0., -derivative*signs[..., None])*margin
    strong = ((abs(strongest) >= 8.) & (competing.max(-1) < .75*abs(strongest)) &
              (hi-lo <= 5.) & inside)
    coherent = strong.all(0) & (signs[0]*signs[1] > 0.)
    offset = estimate-center
    # Compensate for the slightly different columns selected in the two eyes.
    coherent &= abs(offset[0]-offset[1]) <= 1.
    return estimate, coherent


def bounds(pose, x, y, mask, *, quantization=.5):
    """Require separate left/right and spatial half-block support.

    The coordinate uncertainty is a row interval, not an independent sample
    count. Sub-pixel averaging over this same boundary cannot shrink it.
    """
    low, high, valid = intersect(pose, x, y)
    need(quantization >= 0., "negative_resolution")
    for offset in (-quantization, quantization):
        a, b, occupied = intersect(pose, x, y+offset)
        low, high = np.minimum(a, low), np.maximum(b, high)
        valid &= occupied
    valid = valid.all(0) & mask
    need(valid.mean() >= .55 and valid.sum() >= 12, "weak_merged_transition")
    votes = []
    for part in np.array_split(np.arange(len(mask)), 2):
        keep = part[valid[part]]
        need(len(keep) >= max(5, .44*len(part)), "missing_roof_extent")
        for eye in (0, 1):
            votes.append([float(np.median(low[eye, keep])), float(np.median(high[eye, keep]))])
    intervals = np.asarray(votes)
    overlap = [float(intervals[:, 0].max()), float(intervals[:, 1].min())]
    need(overlap[1] >= overlap[0], "inconsistent_interval")
    # All four subgroups must exclude zero in the same direction to
    # authorize a displacement. Intersection alone can make a single
    # exceptional half look as decisive as four regions.
    envelope = [float(intervals[:, 0].min()), float(intervals[:, 1].max())]
    delta = float(np.clip(0., *envelope))
    return dict(compatible=overlap, enclosing=envelope, delta_mm=delta,
                pairs=int(valid.sum()), extent=float(valid.mean()))


def observe(pose, eyes):
    x, lo, hi = sections(pose)
    y, visible = positions(eyes, x, lo, hi)
    report = bounds(pose, x, y, visible)
    return dict(report, top_px=float(np.median((hi-lo)[:, visible])))


def _agreement(ev, pose, chart, audit):
    """A level and an estimated orientation must give compatible evidence."""
    from geometry_v11.optics import projective as pg
    from geometry_v11.quality import slabs
    first = observe(pose, ev.eyes)
    audit["original"] = first
    need(first["delta_mm"] != 0., "height_inside_interval")
    level = slabs.level(pose.axes, chart.n)
    center = pose.points()[::2].mean(0)+.5*pose.side[0]*level[0]
    fixed = pg.Pose(center, level, pose.side, pose.cam)
    other = observe(fixed, ev.eyes)
    audit["upright"] = other
    need(other["delta_mm"]*first["delta_mm"] > 0., "upright_ambiguity")
    low = max(v["enclosing"][0] for v in (first, other))
    high = min(v["enclosing"][1] for v in (first, other))
    need(low <= high, "upright_disjoint")
    return float(np.clip(0., low, high))


def attempt(state, baseline, frames, audit):
    """One diagnostic update. Preserve every native and installation veto."""
    from geometry_v11 import measure
    from geometry_v11.optics import projective as pg
    from geometry_v11.quality import slabs
    from geometry_v11.joint import current
    from geometry_v11.quality import solid_evidence, visibility
    from geometry_v11.v19 import acquire, discover_compact, refine
    ev, chart = state.evidence, state.chart
    proposal = baseline.proposal
    review = proposal.get("review", {})
    roof = review.get("checks", {}).get("roof_evidence")
    try:
        need(review.get("applied") is True and roof == "unresolved", "inapplicable")
        need(state.trace.get("floor_observed") is True, "unobserved_floor")
        pose = pg.Pose.read(proposal["corners"], chart.cam)
        correction = _agreement(ev, pose, chart, audit)
        audit["delta_mm"] = correction
        side = pose.side.copy()
        side[0] += correction
        need(side[0] > 1., "invalid_height")
        trial = pg.Pose(pose.center+.5*correction*pose.axes[0], pose.axes, side, pose.cam)
        system = slabs.preparation(chart, ev.eyes, *ev.observed, state.proposal, photometry=False)
        candidate, _ = refine._admit(system, trial, proposal, review["checks"])
    except measure.NUMERIC as exc:
        audit.update(reason=str(exc)[:72], applied=False)
        return proposal
    if state.zones is not None:
        state.zones.disjoint(candidate)
    engine = current.Refit(chart, ev.eyes, *ev.observed, candidate)
    visibility.check(frames, chart.cam, candidate)
    solid_evidence.check(candidate, chart.cam, ev.eyes, ev.observed, refit=engine)
    if "half_check" in state.trace:
        acquire.half_check(audit, ev, engine, review=True)
        if state.trace.get("source") == "measured_compact":
            audit["review_held"] = discover_compact.recheck(candidate, chart, ev, frames)
    audit["applied"] = True
    return dict(candidate, tested_only=True, released=False)
