"""Offline matched solves. Only one column per supported face differs."""
import numpy as np

from ... import measure
from ...joint import lines
from ...optics import projective as pg
from ...panels import need
from ...quality import slabs
from ...v19 import refine
from ..face_consensus import WIDTH
from . import support, surface


def eliminate(h, rhs, count=7):
    """Eliminate the small nuisance block, retaining its influence on pose."""
    if len(rhs) == count:
        return np.linalg.solve(h, -rhs)
    cross, local = h[:count, count:], h[count:, count:]
    inv = np.linalg.solve(local, np.c_[cross.T, rhs[count:]])
    pose = np.linalg.solve(h[:count, :count] - cross @ inv[:, :-1],
                           cross @ inv[:, -1] - rhs[:count])
    return np.r_[pose, -inv[:, -1] - inv[:, :-1] @ pose]


class Problem:
    """Use V19's fixed-upright branch for both experimental arms.

    One common seed, measured ridges, native representatives, regional
    precision cap, floor, projection prior, trust region and stopping rule.
    No view-specific variant is selected by the score.
    """
    def __init__(self, system, eyes):
        self.system = system
        seed, data = system.seed, system.data
        need(np.count_nonzero(data.counts) >= 2, "few_supported_planes")
        need(np.linalg.norm(seed.axes[0] - system.chart.n) <= np.deg2rad(3.),
             "conflicting_upright")
        self.rims = refine._ridges(eyes, seed.points(), seed.cam)
        self.optics = refine._Edges([self.rims])
        yaw = np.r_[np.zeros(3), seed.axes[0], np.zeros(3)]
        self.free = np.column_stack([np.eye(9)[:, :3], yaw, np.eye(9)[:, 6:]])
        self.sigma = refine._SIGMA[[0, 1, 2, 4, 6, 7, 8]]
        self.floor_sigma = np.hypot(2., .004*seed.center[2])
        self.axis = data.ray[:, 3].astype(int)
        w = data.inverse_sigma**2
        mass = np.bincount(self.axis, weights=w, minlength=3)
        self.precision = w/(1.+mass[self.axis]*.025**2)

    def normal(self, pose, change, active, unit):
        system = self.system
        p, g, dn = pose.differential()
        uv, duv = pg.optical(pose.cam, p, g)
        cost, edge_h, edge_rhs = self.optics.normal(uv, duv, self.free)
        prior = np.r_[self.sigma**-2, np.ones(len(active))]
        h, rhs = np.diag(prior), change*prior
        cost += .5*change @ rhs
        h[:7, :7] += edge_h
        rhs[:7] += edge_rhs
        q, dq, extra = surface.native(pose, system.data, change[7:]*unit, active, (p, g, dn))
        ground, dg = pg.ground(system.chart, pose, p, g, dn, direction=.008,
                               uncertainty=self.floor_sigma)
        rows = [(q, np.column_stack([dq @ self.free, extra*unit]), self.precision, WIDTH),
                (ground, dg @ self.free, np.ones(4), 2.)]
        if not refine._broad(system.data):
            rows.append(((uv-system.before).ravel(), duv.reshape(-1, 9) @ self.free,
                         np.full(uv.size, .125), 6.))
        for residual, jac, precision, radius in rows:
            robust = np.hypot(1., residual/radius)
            wt = jac.T*(precision/robust)
            cols = jac.shape[1]
            h[:cols, :cols] += wt @ jac
            rhs[:cols] += wt @ residual
            cost += radius**2*(precision @ (robust - 1.))
        return cost, h, rhs

    def solve(self, selected):
        active = tuple(sorted(selected))
        unit = np.array([selected[k]["unit_mm"] for k in active], float)
        sigma = np.r_[self.sigma, np.ones(len(active))]
        seed = pose = self.system.seed
        change = np.zeros(len(sigma))
        cost, h, rhs = self.normal(seed, change, active, unit)
        for _ in range(5):
            step = eliminate(h, rhs)
            if np.linalg.norm(step/sigma) < .0002:
                break
            for _ in range(4):
                trial = pose.step(self.free @ step[:7])
                delta = lines.projection(trial.points(), seed.cam)-self.system.before
                ratio = max(np.max(np.linalg.norm(delta, axis=2))/4.,
                            np.max(abs(np.log(trial.side/seed.side)))/refine._SHAPE_LIMIT)
                if ratio < 1.:
                    break
                step *= .56/ratio
            else:
                break
            new, h, rhs = self.normal(trial, change+step, active, unit)
            if new > cost:
                break
            pose, cost = trial, new
            change += step
        amp = change[7:]*unit
        need(all(selected[k]["sign"]*a > 0. for k, a in zip(active, amp, strict=True)),
             "fit_sign_conflict")
        return pose, active, amp

    def release(self, pose, active, amp, eyes):
        """Review the hull with the original *flat*, unmodified evidence."""
        system = self.system
        seed, data = system.seed, system.data
        before = refine._cost(system, seed)
        native = float(np.median(abs(data.error(seed.points(), seed.cam))))
        need(np.isfinite([before, native]).all(), "invalid_anchor")
        checks = dict(before=native, objective=[before, before])
        last = "no_accepted_hull"
        for candidate, _, _ in refine._alternatives(system, pose, eyes, self.rims):
            try:
                box, proof = refine._admit(system, candidate, dict(method=system.method), checks)
                break
            except measure.NUMERIC as exc:
                last = str(exc)[:80] or last
        else:
            raise ValueError(last)
        model, _ = refine._correct(system, eyes, box, proof)
        if active:
            # The original contact and roof checks may have moved the hull.
            # A selected mode must still help on this final support.
            final = pg.Pose.read(model["corners"], seed.cam)
            curved = surface.native(final, data, amp, active)[0]
            flat = data.error(final.points(), seed.cam)
            for k in active:
                ids = self.axis == k
                gain = np.hypot(flat[ids], WIDTH)-np.hypot(curved[ids], WIDTH)
                need(self.precision[ids] @ gain > 0., "unsupported_final_mode")
        return model


def trials(initial, baseline, validate):
    """Return only independent accepted proposals. Caller owns explicit fallback."""
    results, info = {}, {}
    try:
        need(initial is not None and baseline is not None, "no_initial")
        need(initial.trace.get("floor_observed", True), "unobserved_floor")
        ev = initial.evidence
        system = slabs.preparation(initial.chart, ev.eyes, *ev.observed,
                                   initial.proposal, photometry=False)
        problem = Problem(system, ev.eyes)
        decisions = support.gather(system.seed, system.data, ev)
        info["faces"] = decisions
        active = {k: d for k, d in decisions.items() if d["reason"] == "selected"}
    except measure.NUMERIC as exc:
        why = str(exc)[:80] or "invalid_input"
        return {}, dict(plane=why, flex=why)
    for arm, selected in (("plane", {}), ("flex", active)):
        try:
            need(arm == "plane" or selected, "no_supported_mode")
            pose, keys, amp = problem.solve(selected)
            if keys:
                info["amplitudes_mm"] = {k: float(a) for k, a in zip(keys, amp, strict=True)}
            model = problem.release(pose, keys, amp, ev.eyes)
            if initial.zones is not None:
                initial.zones.disjoint(model)
            results[arm] = validate(model)
            info[arm] = "used"
        except measure.NUMERIC as exc:
            info[arm] = str(exc)[:80] or "invalid_proposal"
    return results, info
