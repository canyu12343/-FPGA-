"""Offline cuboid estimator, no measurements, metadata, files or dataset labels.

The optical unknowns are measured at the midpoint of the two cameras.
A disjoint scalar fit recovers metric scale from the original Q6 samples.
The candidate never votes for its own correctness through a fitted size prior.
"""
from dataclasses import dataclass
import math

import numpy as np

from geometry_v11 import measure
from geometry_v11.joint import current, lines
from geometry_v11.optics import projective as pg
from geometry_v11.panels import need
from geometry_v11.quality import slabs, solid_evidence, visibility
from geometry_v11.v19 import acquire, metric_lines, metric_native, refine


def tangents(strokes, cam, part=None):
    """One plane per edge per eye. Retain both independent optical centres.

    Fit in each sensor's pixel chart. The alternating cuts are held out in
    spatial runs, not claimed as new cameras or independent calibrations.
    """
    out = []
    for s in strokes:
        ok = s.valid.copy()
        if part is not None:
            ok &= (np.arange(len(ok))//5) % 2 == part
        if np.count_nonzero(ok) < 3:
            continue
        xy = s.target[:, ok]
        mean = xy.mean(axis=1)
        uv = xy-mean[:, None]
        eig, axes = np.linalg.eigh(uv.transpose(0, 2, 1)@uv)
        if eig[:, 1].min() <= 0. or eig[:, 0].max() >= eig[:, 1].min():
            continue
        normals = axes[:, :, 0]
        bias = -np.sum(mean*normals, axis=-1)
        # Identical physical line, normals with a common sign. The response
        # of the two eyes is never averaged into a single image.
        if normals[0]@normals[1] < 0.:
            normals[1] *= -1.
            bias[1] *= -1.
        out.append((s.ends, np.column_stack([normals, bias]), s.sigma))
    need(len(out) >= 4, "few_supported_lines")
    return Planes.from_edges(out, cam)


def turn(base, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([base[0], c*base[1]+s*base[2], c*base[2]-s*base[1]])


@dataclass(frozen=True)
class Planes:
    normals: np.ndarray
    bits: np.ndarray
    weights: np.ndarray
    sigma: np.ndarray
    side: np.ndarray
    fx: float

    @classmethod
    def from_edges(cls, strokes, cam):
        """Use paired points at one quarter and three quarters of the edge.

        With p=[fx*X/Z, fx*Y/Z, fx*H/Z, fx*U/Z, fx*V/Z, fx*B/Z], the
        incidence equations are exactly linear in p at fixed orientation.
        U and V here denote directed base spans, not sorted dimensions.
        """
        edges, measured, noise = map(np.asarray, zip(*strokes, strict=True))
        fx = cam["fx"]
        n = measured.copy().astype(float)
        n[:, :, 2] = (n[:, :, 2]+n[:, :, 0]*[cam["cx"], cam["cx"]-cam["d_cx"]]
                      + n[:, :, 1]*cam["cy"])/fx
        n[:, :, 1] *= cam["fy"]/fx
        end = pg.BITS[edges]
        mid = np.array([[.75, .25], [.25, .75]])@end
        # Two rows describe a single noisy line, not two independent edges.
        sig = np.repeat(noise.astype(float), 4)
        shape = (len(edges), 2, 2, 3)
        need(np.isfinite(n).all() and np.isfinite(sig).all() and sig.min() > 0., "bad_lines")
        return cls(np.broadcast_to(n[:, :, None, :], shape).reshape(-1, 3),
                   np.broadcast_to(mid[:, None, :, :], shape).reshape(-1, 3),
                   .5/sig**2, sig, np.tile([.5, .5, -.5, -.5], len(edges)), fx)

    def system(self, axes):
        dot = self.normals@axes.T
        return (np.column_stack([self.normals[:, :2], self.bits*dot, self.side*self.normals[:, 0]]),
                -self.fx*self.normals[:, 2])

    def linearize(self, base, yaw, p):
        axes = turn(base, yaw)
        m, b = self.system(axes)
        d = np.array([np.zeros(3), axes[2], -axes[1]])
        derivative = ((self.normals@d.T)*self.bits)@p[2:5]
        # Divide by depth to express a normalized plane error in actual pixels.
        z = 1.+self.bits@(axes[:, 2]*p[2:5])/self.fx
        need(z.min() > 0., "negative_depth")
        e = (m@p-b)/z
        dz = np.zeros((len(z), 7))
        dz[:, 2:5] = self.bits*axes[:, 2]/self.fx
        dz[:, 6] = self.bits@(d[:, 2]*p[2:5])/self.fx
        j = (np.column_stack([m, derivative])-e[:, None]*dz)/z[:, None]
        w = self.weights/np.hypot(1., e/self.sigma)
        cost = float((self.weights*self.sigma**2)@(np.hypot(1., e/self.sigma)-1.))
        return cost, e, j, w

    def fit(self, base):
        """Profile the yaw. The initial 3D dimensions never enter the solve."""
        best = None
        root = np.sqrt(self.weights)
        # The base directions label the two edge families. Beyond 45 degrees
        # the label assignment itself is ambiguous; do not silently swap it.
        for angle in np.deg2rad(np.arange(-44., 45.)):
            mat, rhs = self.system(turn(base, angle))
            p, _, rank, _ = np.linalg.lstsq(mat*root[:, None], rhs*root, rcond=None)
            if rank != 6 or min(p[2:]) <= 0. or p[5] >= 96.:
                continue
            try:
                loss = self.linearize(base, angle, p)[0]
            except ValueError:
                continue
            if best is None or loss < best[0]:
                best = (loss, angle, p)
        need(best is not None, "no_optical_intersection")
        cost, yaw, p = best
        for _ in range(10):
            _, e, j, w = self.linearize(base, yaw, p)
            root = np.sqrt(w)
            step, _, rank, _ = np.linalg.lstsq(j*root[:, None], -e*root, rcond=None)
            need(rank == 7, "unresolved_angle")
            if np.linalg.norm(step) < 1.e-8:
                break
            for shrink in (1., .5, .25, .125):
                y, trial = yaw+shrink*step[6], p+shrink*step[:6]
                if not (abs(y) < math.pi/4 and min(trial[2:]) > 0. and trial[5] < 96.):
                    continue
                value = self.linearize(base, y, trial)[0]
                if value < cost:
                    cost, yaw, p = value, y, trial
                    break
            else:
                break
        _, residual, j, w = self.linearize(base, yaw, p)
        need(np.isfinite(p).all() and np.linalg.matrix_rank(j) == 7, "no_metric_rank")
        # No trust region or prior is added to this inverse. Keep the spread
        # conditional on the observed gravity and paired line assignment.
        _, sv, vh = np.linalg.svd(j*np.sqrt(w[:, None]), full_matrices=False)
        need(sv[-1] > np.finfo(float).eps*sv[0]*len(j), "no_optical_rank")
        cov = (vh.T/sv**2)@vh
        # A numerical sliver above zero can still be an infinite-distance
        # model. Demand a resolved sign before division by parallax.
        need(p[5] > 3.*math.sqrt(cov[5, 5]), "no_stereo_parallax")
        return Angular(p, turn(base, yaw), self.fx, yaw, cov, residual)


@dataclass(frozen=True)
class Angular:
    p: np.ndarray
    axes: np.ndarray
    fx: float
    yaw: float
    covariance: np.ndarray
    residual: np.ndarray

    @property
    def center(self):
        return np.r_[self.p[:2]/self.fx, 1.]

    @property
    def spans(self):
        return self.p[2:5]/self.fx

    def pose(self, cam, disparity):
        need(self.fx == cam["fx"] and 0. < disparity < 96., "invalid_scale")
        z = self.fx*cam["baseline_mm"]/disparity
        return pg.Pose(self.center*z+[cam["baseline_mm"]*.5, 0., 0.], self.axes,
                       self.spans*z, cam)

    def diagnostic(self):
        # A = V/R^3, measured in consistent units. Propagate the cross
        # terms of the optical normal matrix, including length correlation.
        g = np.zeros(7)
        g[:2] = -3.*self.center[:2]/(self.fx*(self.center@self.center))
        g[2:5] = 1./self.p[2:5]
        return dict(angular_volume=float(np.prod(self.spans)/np.linalg.norm(self.center)**3),
                    log_angular_sensitivity=math.sqrt(max(0., float(g@self.covariance@g))),
                    optical_disparity=float(self.p[5]),
                    disparity_sensitivity=math.sqrt(max(0., float(self.covariance[5, 5]))),
                    yaw_deg=math.degrees(self.yaw),
                    residual_median_px=float(np.median(abs(self.residual))))

    def depth(self, data):
        """Fit one centre disparity to both cameras' face-interior rays.

        For midpoint-normalized face offset a, normal n and left ray r,
        q*a = eta*n.(r-q*ex/(2*fx)), eta=fx*B/Zcentre. Initial values
        come from signed per-cell estimates. Final errors are measured
        in original disparity pixels, with plane-correlated information.
        """
        k = data.ray[:, 3].astype(int)
        used = np.flatnonzero(np.asarray(data.counts) > 0)
        need(len(used) >= 2 and all(data.counts[i] >= 4 for i in used), "few_native_faces")
        offset = self.axes@self.center + np.where(data.index != 0, .5, -.5)*self.spans
        horizontal = self.axes[:, 0]/(2.*self.fx)
        left_dot = np.sum(data.ray[:, :3]*self.axes[k], axis=1)
        midpoint = left_dot - data.code*horizontal[k]
        need(np.all(np.isfinite(midpoint)) and np.all(abs(midpoint) > 1.e-8), "edge_on_ray")
        estimate = data.code*offset[k]/midpoint
        votes = np.array([np.median(estimate[k == i]) for i in used])
        need(votes.min() > 0. and votes.max() < 96., "invalid_native_votes")
        eta = float(np.median(votes))

        def terms(v):
            denominator = offset[k]+horizontal[k]*v
            need(abs(denominator).min() > 1.e-8, "edge_on_face")
            error = v*left_dot/denominator-data.code
            jac = left_dot*offset[k]/denominator**2
            # Keep the correlated per-plane uncertainty from metric_native.
            weight = data.inverse_sigma**2/np.hypot(1., error/.12)
            return error, jac, weight

        for _ in range(8):
            e, j, w = terms(eta)
            precision = w@(j*j)
            need(precision > 0., "no_scale_rank")
            step = -(j*w)@e/precision
            eta += float(step)
            need(0. < eta < 96., "scale_out_of_range")
            if abs(step) < 1.e-8:
                break
        e, j, w = terms(eta)
        return eta, dict(native_disparity=eta, vote_spread_px=float(np.ptp(votes)),
                         cells=list(data.counts), native_sensitivity=float(1./np.sqrt(w@(j*j))),
                         native_median_px=float(np.median(abs(e))),
                         face_median_px=[float(np.median(abs(e[k == i]))) for i in used])


def interior(ev, pose):
    """Retain a full 11 by 11 footprint in both measured views.

    The left nomination and per-tile selection live in metric_native. Apply
    the right half-space test to the original correspondence using Q6, never
    to a filled disparity or a projection predicted by the current shape.
    """
    cloud = metric_native.samples(ev, pose)
    cam = pose.cam
    image = lines.projection(pose.points(), cam)
    records = []
    for half, axis, rows in cloud.records:
        a, b = lines.BITS[lines.BITS != lines.BITS[axis]]
        face = image[:, cloud.index[axis]+np.array([0, a, a+b, b])]
        tangent = np.roll(face, -1, axis=1)-face
        n = tangent[:, :, [1, 0]]*[-1., 1.]
        n *= np.sign(((face.mean(axis=1, keepdims=True)-face)*n).sum(2))[:, :, None]
        # The support of an axis-aligned square in direction n is 5 ||n||_1.
        margin = 5.*abs(n).sum(2)
        left = rows[:, :2]*[cam["fx"], cam["fy"]]+[cam["cx"], cam["cy"]]
        right = left.copy()
        right[:, 0] -= rows[:, 4]+cam["d_cx"]
        points = np.stack([left, right])
        gap = np.einsum("evni,eni->evn", points[:, :, None, :]-face[:, None], n)
        mask = np.all(gap >= margin[:, None], axis=(0, 2))
        if mask.sum() >= 4:
            records.append((half, axis, rows[mask]))
    return metric_native.Interior(cloud.index, records)


def reconstruct(fit, data, cam):
    eta, evidence = fit.depth(data)
    pose = fit.pose(cam, eta)
    info = {**fit.diagnostic(), **evidence}
    need(abs(eta-info["optical_disparity"]) <
         3.*math.hypot(info["disparity_sensitivity"], info["native_sensitivity"]),
         "optical_native_disagree")
    need(max(info["face_median_px"]) <= .28, "face_depth_disagree")
    # The optical geometry changes only by a single scale factor. The pose
    # uses the calibrated rig origin for R, never the left camera radius.
    item = measure.geometry(pose.side[[1, 2, 0]], pose.points(), cam)
    check = item["volume_cm3"]*1000./item["rig_range_mm"]**3
    need(math.isclose(check, info["angular_volume"], rel_tol=1.e-10), "broken_rigid_scale")
    return pose, item, info


def signal(frames):
    need(len(frames) == 8, "burst_required")
    for frame in frames:
        # The legacy preview uses the brighter eye to choose a tone curve.
        # A binocular measurement requires usable signal on each side.
        for channel in ("raw_left", "raw_right"):
            dark, dim, *_ = measure.check_signal(frame[channel], frame[channel], False)
            need(not (dark or dim), "poor_signal")


def solve(state, frames, audit):
    """Independent auxiliary candidate, conditioned on the original edge identities.

    Never use the #157 fine result as a prior. The original proposal only
    nominates visible lines, footprint samples, two base-axis labels and
    orientation of the floor. Existing release checks remain mandatory.
    """
    signal(frames)
    chart, ev, seed = state.chart, state.evidence, state.proposal
    cam = chart.cam
    need(state.trace.get("floor_observed") and state.zones is None, "no_static_floor")
    nominal = pg.Pose.read(seed["corners"], cam)
    base = slabs.level(nominal.axes, chart.n)
    strokes = metric_lines.locate(ev.eyes, nominal)
    audit["strokes"] = len(strokes)
    optics = tangents(strokes, cam)
    fit = optics.fit(base)
    audit["optical"] = fit.diagnostic()
    pose = fit.pose(cam, float(fit.p[5]))
    need(np.array_equal(lines.facing(nominal.points(), cam), lines.facing(pose.points(), cam)),
         "changed_visibility")
    cloud = interior(ev, pose)
    halves = []
    for section in (0, 1):
        subset = tangents(strokes, cam, section)
        folded = subset.fit(base)
        candidate, item, info = reconstruct(folded, cloud.subset(section+1), cam)
        halves.append((candidate, item, info))
    ratio = np.log([list(m["dims"])+[m["volume_cm3"], m["rig_range_mm"], t["angular_volume"]]
                    for _, m, t in halves])
    audit["split_abs_log_pct"] = (100.*abs(ratio[0]-ratio[1])).tolist()
    # Independent time slices and spatially disjoint edge cuts share a grid
    # and calibration. Their spread is a rejection diagnostic, no certificate.
    gaps = [abs(t["optical_disparity"]-t["native_disparity"]) for _, _, t in halves]
    audit["split_optical_px"] = gaps
    pose, item, info = reconstruct(fit, cloud.subset(None), cam)
    audit["combined"] = info
    need(np.array_equal(lines.facing(nominal.points(), cam), lines.facing(pose.points(), cam)),
         "changed_visibility")
    # Cross-test the two physical predictions against the other half's
    # measured Q6 rays and their own full stereo projection.
    ref = lines.projection(pose.points(), cam)
    held = []
    for section, (other, _, _) in enumerate(halves):
        test = cloud.subset(2-section)
        held.append(float(np.median(abs(test.error(other.points(), cam)))))
        shift = lines.projection(other.points(), cam)-ref
        need(np.max(np.linalg.norm(shift, axis=2)) <= 4., "unstable_optical_folds")
    audit["held_native_px"] = held
    need(max(held) <= .28, "inconsistent_native_folds")
    gravity_gap = float(pose.points()[::2].mean(0)@chart.n+chart.h)
    audit["base_gap_mm"] = gravity_gap
    floor_noise = float(state.trace["floor"]["sigma_px"])
    need(abs(gravity_gap)*info["native_disparity"]/chart.h <= max(.28, 3.*floor_noise),
         "unconfirmed_ground_contact")
    # Reject any changed support or calibration that a local optimizer could
    # have exploited. The external candidate faces the identical old gates.
    verified = interior(ev, pose)
    for part in (1, 2):
        data = verified.subset(part)
        need(np.count_nonzero(data.counts) >= 2 and
             np.median(abs(data.error(pose.points(), cam))) <= .28, "lost_original_support")
    item["method"] = seed["method"]
    engine = current.Refit(chart, ev.eyes, *ev.observed, item)
    visibility.check(frames, cam, item)
    solid_evidence.check(item, cam, ev.eyes, ev.observed, refit=engine)
    trace = {}
    acquire.half_check(trace, ev, engine, review=True)
    audit["temporal_checks"] = len(trace["review_half_check"])
    # Diagnostic only. No metric result can be published without _admit.
    audit["unreleased"] = dict(item, decision="diagnostic_only")
    system = slabs.preparation(chart, ev.eyes, *ev.observed, seed, photometry=False)
    initial = float(np.median(abs(system.data.error(nominal.points(), cam))))
    before = refine._cost(system, nominal)
    checks = dict(before=initial, objective=[before, before])
    item, proof = refine._admit(system, pose, seed, checks)
    audit["release"] = proof
    return dict(item, decision="paired_angular_native")
