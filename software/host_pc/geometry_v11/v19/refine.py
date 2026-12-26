"""Subpixel stereo refinement of an already observed, stationary cuboid.

The only measurements are calibrated rays, native disparity, paired intensity
edges and the independently estimated support plane. Solve for yaw, two image
coordinates, disparity scale and three spans. A sufficiently well measured
roof and wall permit a second check of the assumed upright. A fixed-orientation
estimator is retained as a fallback and as an independent veto.
"""
import cv2
import numpy as np

from .. import measure
from ..joint import lines
from ..optics import projective as pg
from ..panels import need
from ..quality import slabs, solid_evidence, static_review, visibility
from . import refine_pose, refine_roof


# Translation in image px, disparity px, yaw in radians, apparent spans in px.
_SIGMA = np.array([3., 3., .24, .02, .04, .02, 6., 6., 6.])
_SHAPE_LIMIT = np.log(1.08)


def _ridges(eyes, vertices, cam):
    """Measure paired intensity transitions at corresponding world fractions."""
    pairs = np.asarray(lines.visible(vertices, cam), int)
    need(len(pairs) >= 3, "too_few_projected_lines")
    ids = pairs[:, :2]
    uv = lines.projection(vertices, cam)
    start = uv[:, ids[:, 0]]
    vec = uv[:, ids[:, 1]]-start
    length = np.linalg.norm(vec, axis=-1)
    normal = vec[..., [1, 0]]*[-1., 1.]/np.maximum(.1, length[..., None])
    s = np.linspace(.075, .925, 49)
    world = vertices[ids[:, 0], None]*(1.-s[:, None])+vertices[ids[:, 1], None]*s[:, None]
    centers = lines.projection(world, cam)
    offsets = np.arange(-6., 6.01, .5)
    xy = centers[..., None, :]+offsets[:, None]*normal[:, :, None, None]
    extent = np.array(eyes[0].shape[::-1])
    good = np.all((xy > 1.) & (xy < extent-2.), axis=(0, 3, 4)) & (length.min(0)[:, None] > 8.)
    # An unresolved strip cannot support both its front and rear edges.
    for i in range(len(ids)):
        near = np.flatnonzero((abs(normal[0]@normal[0, i]) > .95) & (np.arange(len(ids)) != i))
        if not len(near):
            continue
        delta = centers[:, i:i+1]-start[:, near, None]
        gap = abs(np.sum(delta*normal[:, near, None], axis=-1))
        t = np.sum(delta*vec[:, near, None], axis=-1)/np.maximum(.1, length[:, near, None]**2)
        good[i] &= ~np.any((gap < 3.2) & (t >= -.01) & (t <= 1.01), axis=(0, 1))
    img = np.array([lines.sample(k, v) for k, v in zip(eyes, xy, strict=True)])
    deriv = img[..., 4:]-img[..., :-4]
    domain = offsets[2:-2]
    # Saturation prevents a printed letter from dominating a long, weak rim.
    # Select one signed band jointly, then localize each eye independently.
    g = deriv/np.hypot(12., deriv)
    joint = (g[0]+g[1])*.5*np.maximum(0., 1.-abs(g[0]-g[1]))*good[..., None]
    strength = np.maximum(0., np.stack([joint, -joint]))
    score = strength.mean(2)*np.exp(-.5*(domain/2.32)**2)
    idx = score.transpose(1, 0, 2).reshape(len(ids), -1).argmax(1)
    sign = np.where(idx < len(domain), 1., -1.)
    center = domain[idx % len(domain)]
    signed = deriv*sign[None, :, None, None]
    band = signed*(abs(domain-center[:, None]) <= 1.65)[None, :, None]
    peak = band.max(axis=-1).min(0)
    pick = band.argmax(axis=-1)
    valid = good & (peak > 4.) & (abs(pick[0]-pick[1]) <= 3)
    weights = np.maximum(0., signed)**2*(abs(domain-domain[pick][..., None]) <= 1.75)
    off = (weights@domain)/np.maximum(.001, weights.sum(-1))
    valid &= (abs(off[0]-off[1]) < 1.3) & (np.max(abs(off-center[None, :, None]), axis=0) < 1.9)
    wt = peak/np.hypot(14., peak)*valid
    avg = wt.mean(1)
    on = (avg > .15) & (valid.mean(1) >= .34)
    need(np.count_nonzero(on) >= 3, "unresolved_ridges")
    u, v = np.nonzero(on[:, None] & valid)
    target = centers[:, u, v]+normal[:, u]*off[:, u, v, None]
    outer = pairs[:, 2].astype(bool)
    sigma = np.where(outer, .54, .74)
    support = np.clip(length.min(0)/8., 1., 14.)
    spread = sigma[u]*np.sqrt(s.size/(support[u]*wt[u, v]))
    return lines.Lines(ids[u], target, spread, avg, outer, valid.mean(1))


def _floor_seam(eyes, pose, system):
    """Bracket a dark contact seam from above, never extend an unsupported wall.

    The bright-to-dark transition can lie a pixel above the contact seam. Its
    trough can also be a shadow extending onto the floor. Split the interval
    only when a visible, depth-supported wall is floating above measured ground.
    """
    cam = pose.cam
    vertices = pose.points()
    gap = vertices[::2].mean(0)@system.chart.n+system.chart.h
    need(gap > 0., "not_floating")
    ids = []
    for a, b, outside in lines.visible(vertices, cam):
        if (a | b) & 1 or not outside:
            continue
        axis = 2 if (a ^ b) == 2 else 1
        data = system.data
        if data.counts[axis] < 8 or data.index[axis] != (a & (1 << axis)):
            continue
        # Do not correct a seam if all reliable returns are near the lid,
        # or if a printed patch covers only one end of this wall.
        side = data.ray[:, 3] == axis
        depth = cam["fx"]*cam["baseline_mm"]/data.code[side]
        local = data.ray[side, :3]*depth[:, None]-vertices[a]
        low = (local@pose.axes[0])/pose.side[0]
        along = (local@pose.axes[3-axis])/pose.side[3-axis]
        base = along[(low >= 0.) & (low < .5) & (along >= 0.) & (along <= 1.)]
        if len(base) >= 8 and np.ptp(base) >= .5:
            ids.append((a, b))
    need(ids, "no_supported_foot")
    ids = np.asarray(ids)
    s = np.linspace(.12, .88, 41)
    points = vertices[ids[:, 0], None, :]*(1.-s[:, None])+vertices[ids[:, 1], None, :]*s[:, None]
    edges = lines.projection(points, cam)
    dirs = edges[:, :, -1]-edges[:, :, 0]
    lens = np.linalg.norm(dirs, axis=-1)
    n = dirs[..., [1, 0]]*[-1., 1.]/np.maximum(1., lens[..., None])
    uv = lines.projection(vertices, cam)
    n *= np.sign(np.sum((edges.mean(2)-uv.mean(1)[:, None])*n, -1))[..., None]
    offsets = np.arange(-6., 6.01, .5)
    xy = edges[..., None, :]+offsets[:, None]*n[:, :, None, None, :]
    safe = np.all((xy > 1.) & (xy < np.array(eyes[0].shape)[::-1]-2.), axis=(0, 3, 4))
    sig = np.array([lines.sample(im, px) for im, px in zip(eyes, xy, strict=True)])
    inside = np.median(sig[..., :4], -1)
    outside = np.median(sig[..., -4:], -1)
    ref = .5*(inside+outside)
    core = sig[..., 6:-6]
    low = np.minimum(inside, outside)-core.min(-1)
    pos = offsets[core.argmin(-1)+6]
    weight = np.maximum(0., ref[..., None]-sig)**2*(abs(offsets-pos[..., None]) <= 2.5)
    valley = (weight@offsets)/np.maximum(.001, weight.sum(-1))
    mask = safe & (low.min(0) >= 6.) & (abs(valley[0]-valley[1]) <= .8)
    mask &= abs(valley).max(0) <= 2.8
    enough = (mask.mean(1) > .44) & (lens.min(0) > 24.)
    motion = lines.projection(points-pose.axes[0], cam)-edges
    shift = np.sum(n[:, :, None, :]*motion, -1)
    good = mask & enough[:, None] & (shift.min(0) > .2)
    need(good.sum() >= 10, "weak_floor_seam")
    delta = valley[:, good]/shift[:, good]
    offset = float(np.median(delta))
    scale = float(np.median(shift[:, good]))
    need(offset > 0. and np.median(abs(delta-offset))*scale <= .65, "inconsistent_floor_seam")
    # Move the bottom only. All four top corners remain fixed.
    dz = min(.5*offset, .5*gap, 1./scale)
    side = pose.side.copy()
    side[0] += dz
    return pg.Pose(pose.center-.5*dz*pose.axes[0], pose.axes, side, cam), float(dz)


def _broad(data):
    # The native selector caps the independent support of one face at 42
    # tiles. A handful of returns on a narrow lid cannot measure its tilt.
    return min(data.counts[0], max(data.counts[1:])) >= 42


class _Edges:
    """Reduce each projected segment to five sufficient sums per iteration.

    The normal derivative at a sample is ga + t*(gb-ga). Both endpoint
    derivatives are shared by all samples on this edge. Keeping the first
    two weighted moments of t avoids a samples-by-parameters Jacobian.
    """
    def __init__(self, groups, extra=None):
        items = [(r, r.spread**-2/len(groups)) for r in groups]
        if extra is not None:
            items.append((extra, extra.spread**-2))
        ids = np.vstack([r.edges for r, _ in items])
        edge_id = ids[:, 0]*8+ids[:, 1]
        keys, inverse = np.unique(np.r_[edge_id, edge_id+64], return_inverse=True)
        self.a, self.b = keys//64*8+keys//8 % 8, keys//64*8+keys % 8
        self.sample = inverse
        self.xy = np.concatenate([r.target for r, _ in items], axis=1).reshape(-1, 2)
        self.weight = np.tile(np.concatenate([w for _, w in items]), 2)

    def normal(self, uv, du, free):
        uv = uv.reshape(16, 2)
        du = du.reshape(16, 2, 9)
        a = uv[self.a]
        d = uv[self.b]-a
        length = np.maximum(1.e-10, np.linalg.norm(d, axis=1))
        n = d[:, [1, 0]]*[-1., 1.]/length[:, None]
        def jac(i):
            return -np.einsum("ij,ijk->ik", n, du[i])@free

        g = jac(self.a)
        v = jac(self.b)-g
        i = self.sample
        delta = self.xy-a[i]
        err = np.einsum("ij,ij->i", delta, n[i])
        t = np.einsum("ij,ij->i", delta, (d/length[:, None]**2)[i])
        radius = np.hypot(1., err/.62)
        cost = .62**2*(self.weight@(radius-1.))
        w = self.weight/radius
        def moment(weight):
            return np.bincount(i, weight, minlength=len(g))

        u = moment(w*t)
        h = (g.T*moment(w))@g+(v.T*moment(w*t*t))@v
        cross = (g.T*u)@v
        rhs = g.T@moment(w*err)+v.T@moment(w*err*t)
        return cost, h+cross+cross.T, rhs


def _fit(system, eyes, *, relevel=False):
    seed, data = system.seed, system.data
    need(np.count_nonzero(data.counts) >= 2, "few_supported_planes")
    tilt = np.linalg.norm(seed.axes[0]-system.chart.n)
    need(tilt <= np.deg2rad(3.), "conflicting_upright")
    if relevel:
        need(_broad(data), "weak_upright")
        groups = system.groups
        free = np.eye(9)
        free[3:6, 3:6] = seed.axes[[1, 0, 2]].T
        sigma = _SIGMA
    else:
        groups = [_ridges(eyes, seed.points(), seed.cam)]
        yaw = np.r_[np.zeros(3), seed.axes[0], np.zeros(3)]
        free = np.column_stack([np.eye(9)[:, :3], yaw, np.eye(9)[:, 6:]])
        sigma = _SIGMA[[0, 1, 2, 4, 6, 7, 8]]
    prior = np.diag(sigma**-2)
    if relevel:
        # A fresh orientation must preserve the well measured roof height
        # within one half-pixel per eye (two independent intensity readings).
        prior[-3, -3] += 2./.5**2
    # All 7x7 tiles on a face share a calibration / matching uncertainty.
    # Saturate the information in each plane independently.
    axis = data.ray[:, 3].astype(int)
    w = data.inverse_sigma**2
    mass = np.bincount(axis, weights=w, minlength=3)
    weights = w/(1.+mass[axis]*(.02 if relevel else .025)**2)
    optics = _Edges(groups)
    floor_sigma = np.hypot(2., .004*seed.center[2])
    projection_prior = relevel or not _broad(data)

    def linearize(pose, change):
        p, g, dn = pose.differential()
        uv, du = pg.optical(seed.cam, p, g)
        cost, h, rhs = optics.normal(uv, du, free)
        q, dq = pg.native(pose, data, p, g, dn)
        rows = [(q, dq, weights, .18)]
        ground, dg = pg.ground(system.chart, pose, p, g, dn, direction=.008, uncertainty=floor_sigma)
        rows.append((ground, dg, np.ones(4), 2.))
        if projection_prior:
            rows.append(((uv-system.before).ravel(), du.reshape(-1, 9), np.full(uv.size, .125), 6.))
        h += prior
        rhs += prior@change
        cost += .5*change@(prior@change)
        for r, j, weight, limit in rows:
            m = j@free
            rad = np.hypot(1., r/limit)
            c = m.T*(weight/rad)
            h += c@m
            rhs += c@r
            cost += limit**2*(weight@(rad-1.))
        return cost, h, rhs

    change = np.zeros(len(sigma))
    pose = seed
    cost, h, rhs = linearize(seed, change)
    for _ in range(5):
        step = np.linalg.solve(h, -rhs)
        if np.linalg.norm(step/sigma) < .0002:
            break
        for _ in range(4):
            candidate = pose.step(free@step)
            delta = lines.projection(candidate.points(), seed.cam)-system.before
            ratio = max(np.max(np.linalg.norm(delta, axis=2))/4.,
                        np.max(abs(np.log(candidate.side/seed.side)))/_SHAPE_LIMIT)
            if ratio < 1.:
                break
            step *= .56/ratio
        else:
            break
        new, h, rhs = linearize(candidate, change+step)
        if new > cost:
            break
        pose, cost = candidate, new
        change += step
    return pose, None if relevel else groups[0]


def _cost(system, pose):
    """Use the original release objective unchanged, including its native weights."""
    r, _, w, s = system.jac(pose, 1., 0.)
    return float(np.sum((w*s)**2*(np.hypot(1., r/s)-1.)))


def _contact(system, pose, rims, *, height=False):
    """Constrain the base centre to the measured floor in one stereo pose.

    Left-eye centre elevation and both apparent base spans are invariant.
    Initially keep apparent height too. A nested model can change only this
    extra span while retaining the same contact constraint and footprint.
    """
    chart, data = system.chart, system.data
    # Each row of this basis is a parameter of Pose.step. Removing vertical
    # image translation resolves the ambiguity between height and distance.
    basis = np.eye(9)
    basis[3:6, 3:6] = pose.axes[[1, 0, 2]].T
    active = [0, 2, 3, 4, 5, 6] if height else [0, 2, 3, 4, 5]
    free = basis[:, active]
    prior = np.diag(_SIGMA[active]**-2)
    total = np.zeros(len(active))
    optics = _Edges(system.groups, rims)
    start = lines.projection(pose.points(), pose.cam)
    for _ in range(5):
        p, g, dn = pose.differential()
        uv, du = pg.optical(pose.cam, p, g)
        _, h, rhs = optics.normal(uv, du, free)
        q, dq = pg.native(pose, data, p, g, dn)
        m = dq@free
        c = m.T*(data.inverse_sigma**2/np.hypot(1., q/.18))
        h += c@m+prior
        rhs += c@q+prior@total
        gap = p[::2].mean(0)@chart.n+chart.h
        grad = (chart.n@g[::2].mean(0))@free
        # Lagrange multiplier for grad @ step = -gap. A simple global
        # rescaling would preserve left pixels but violate right rays.
        kkt = np.vstack([np.c_[h, grad], np.r_[grad, 0.]])
        step = -np.linalg.solve(kkt, np.r_[rhs, gap])[:-1]
        total += step
        pose = pose.step(free@step)
        if np.linalg.norm(step/_SIGMA[active]) < .0001:
            break
    points = pose.points()
    need(abs(points[::2].mean(0)@chart.n+chart.h) < .01, "unresolved_contact")
    excursion = np.linalg.norm(lines.projection(points, pose.cam)-start, axis=2)
    need(excursion.max() <= 1.5, "unstable_contact")
    return pose


def _alternatives(system, pose, eyes, rims):
    """Use the smallest physical model passing all release checks."""
    chart = system.chart
    gap = pose.points()[::2].mean(0)@chart.n+chart.h
    if gap > 0.:
        try:
            corrected, seam = _floor_seam(eyes, pose, system)
            yield corrected, seam, "seam"
        except measure.NUMERIC:
            pass
    elif (gap < 0. and -gap <= np.hypot(2., .004*pose.center[2])
          and not _broad(system.data) and min(system.data.counts[1:]) >= 8):
        # A fully supported lid already supplies the elevation observation.
        # Do not rotate it away from the independently measured upright.
        try:
            if rims is None:
                rims = _ridges(eyes, system.seed.points(), pose.cam)
            # Both lower edge runs must be observed. Do not extrapolate a
            # hidden bottom from a single vertical or a cropped image.
            seen = np.unique(rims.edges[np.all((rims.edges & 1) == 0, axis=1)], axis=0)
            need(len(seen) >= 2, "unseen_contact")
            yield _contact(system, pose, rims), 0., "contact"
            yield _contact(system, pose, rims, height=True), 0., "contact_height"
        except measure.NUMERIC:
            pass
    yield pose, 0., "none"


def _candidate(system, eyes, *, relevel=False):
    pose, rims = _fit(system, eyes, relevel=relevel)
    seed, data = system.seed, system.data
    before = _cost(system, seed)
    initial = float(np.median(abs(data.error(seed.points(), seed.cam))))
    need(np.isfinite([before, initial]).all(), "invalid_seed_cost")
    for candidate, seam_mm, contact in _alternatives(system, pose, eyes, rims):
        if np.linalg.norm(candidate.axes[0]-system.chart.n) > np.deg2rad(3.):
            continue
        after = _cost(system, candidate)
        if after > before+1.e-8:
            continue
        p = candidate.points()
        delta = lines.projection(p, seed.cam)-system.before
        shift = float(np.max(np.linalg.norm(delta, axis=2)))
        native = float(np.median(abs(data.error(p, seed.cam))))
        if (not np.isfinite([after, shift, native]).all() or shift > 4.
                or np.max(abs(np.log(candidate.side/seed.side))) > _SHAPE_LIMIT
                or native > min(.28, initial+.045)):
            continue
        box = measure.geometry(candidate.side[[1, 2, 0]], p, seed.cam)
        axis = candidate.axes[1]
        yaw = float(np.arctan2(np.cross(seed.axes[1], axis)@seed.axes[0], seed.axes[1]@axis))
        checks = dict(tiles=data.counts, before=initial, after=native, contour_shift_px=shift,
                      objective=[before, after], yaw_rad=yaw, floor_seam_mm=seam_mm,
                      relevel=bool(relevel), contact=contact,
                      foot_mm=float(p[::2].mean(0)@system.chart.n+system.chart.h))
        return dict(box, method=system.method), checks
    if not relevel and _broad(data):
        return _candidate(system, eyes, relevel=True)
    raise ValueError("no_supported_rotation_improvement")


def _admit(system, pose, prior, checks):
    """Recheck every original gate against the initial hull, never the last step."""
    seed, data = system.seed, system.data
    need(np.count_nonzero(data.counts) >= 2, "few_supported_planes")
    need(np.linalg.norm(pose.axes[0]-system.chart.n) <= np.deg2rad(3.), "conflicting_upright")
    points = pose.points()
    shift = float(np.max(np.linalg.norm(lines.projection(points, seed.cam)-system.before, axis=2)))
    need(shift <= 4. and np.max(abs(np.log(pose.side/seed.side))) <= _SHAPE_LIMIT,
         "outside_local_basin")
    residual = float(np.median(abs(data.error(points, seed.cam))))
    need(residual <= min(.28, checks["before"]+.045), "weak_depth_support")
    objective = _cost(system, pose)
    need(objective <= checks["objective"][0]+1.e-8, "no_reprojection_gain")
    # An unresolved top is absent from the old objective. It may supply H,
    # but cannot buy a worse side fit by changing the shape elsewhere.
    need(objective <= checks["objective"][1]+1.e-8, "weaker_sides")
    box = measure.geometry(pose.side[[1, 2, 0]], points, seed.cam)
    proof = dict(checks, contour_shift_px=shift, after=residual,
                 objective=[checks["objective"][0], objective],
                 foot_mm=float(points[::2].mean(0)@system.chart.n+system.chart.h))
    return dict(box, method=prior["method"]), proof


def _correct(system, eyes, item, checks):
    """Distinguish a weak rear span, a conflicting upright and a missing lid."""
    pose = pg.Pose.read(item["corners"], system.seed.cam)
    counts = system.data.counts
    check = dict(checks)
    observed = any(np.any(g.edges[:, 0] & g.edges[:, 1] & 1) for g in system.groups)
    check["roof_evidence"] = "native" if counts[0] else "line" if observed else "unresolved"
    if counts[0] and np.count_nonzero(counts[1:]) == 1:
        try:
            rims = _ridges(eyes, system.seed.points(), pose.cam)
            trial, audit = refine_roof.rear(system, pose, rims, _cost)
            item, check = _admit(system, trial, item, check)
            check["rear"] = audit
        except measure.NUMERIC as exc:
            check["rear_held"] = str(exc)[:72]
    if counts[0] or observed or min(counts[1:]) < 8:
        return item, check
    tilt = np.linalg.norm(pose.axes[0]-system.chart.n)
    if tilt > np.deg2rad(3.):
        try:
            seed = system.seed
            rims = _ridges(eyes, seed.points(), seed.cam)
            turn = refine_pose.direction(system, rims)
            optics = _Edges([*system.groups, rims])
            accepted = False
            for fraction in (1., .5):
                axes = seed.axes@cv2.Rodrigues(turn*fraction)[0].T
                trial = refine_pose.extent(system, axes, optics)
                try:
                    item, check = _admit(system, trial, item, check)
                except measure.NUMERIC:
                    continue
                check["vanishing"] = dict(fraction=fraction, before_deg=float(np.rad2deg(tilt)),
                    after_deg=float(np.rad2deg(np.linalg.norm(axes[0]-system.chart.n))))
                pose = trial
                accepted = True
                break
            need(accepted, "no_supported_upright")
        except measure.NUMERIC as exc:
            check["vanishing_held"] = str(exc)[:72]
            return item, check
    try:
        trial, audit = refine_roof.inspect(eyes, pose)
        item, check = _admit(system, trial, item, check)
        check.update(roof_evidence="band", band=audit)
    except measure.NUMERIC as exc:
        check["band_held"] = str(exc)[:72]
    return item, check


def propose(state):
    """Numerical proposal only. Not publishable without the installation checks.

    In acquire.reviewed the installation path validates motion, visibility and
    the full solid on the original exposures. Standalone callers use review.
    """
    ev, seed = state.evidence, state.proposal
    if not state.trace.get("floor_observed", True):
        return dict(seed, review=dict(applied=False, reason="unobserved_floor"))
    try:
        system = slabs.preparation(state.chart, ev.eyes, *ev.observed, seed, photometry=False)
        try:
            adjusted, checks = _candidate(system, ev.eyes)
            path = "relevel" if checks["relevel"] else "upright"
        except measure.NUMERIC:
            adjusted, checks = static_review.evaluate(system)
            path = "six"
        adjusted, checks = _correct(system, ev.eyes, adjusted, checks)
    except measure.NUMERIC as reason:
        return dict(seed, review=dict(applied=False, reason=str(reason)[:72]))
    return dict(adjusted, review=dict(applied=True, path=path, checks=checks))


def review(state, frames):
    """Independent, read-only review. Visibility and exterior vetoes propagate."""
    adjusted = propose(state)
    if not adjusted["review"]["applied"]:
        return adjusted
    visibility.check(frames, state.chart.cam, adjusted)
    solid_evidence.outside(adjusted, state.chart.cam, state.evidence.observed)
    if state.zones is not None:
        state.zones.disjoint(adjusted)
    return adjusted
