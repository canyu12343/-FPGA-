"""Tiny numerical controls. No image, archive, label or station reader."""
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from _serial import HERE, room, start
if __name__ == "__main__":
    start(synthetic=True)

import numpy as np
import contract
from geometry_v11.joint import bundle, lines
from geometry_v11.optics import projective as pg
from geometry_v11.v19 import refine
from geometry_v11.v20.flex_face import solver, support, surface


def box():
    cam = dict(fx=610., fy=605., cx=317., cy=243., baseline_mm=32., d_cx=-1.75)
    c, s = np.cos(.53), np.sin(.53)
    axes = np.array([[0., -1., 0.], [c, 0., s], [-s, 0., c]])
    return pg.Pose(np.array([40., 185., 910.]), axes, np.array([195., 280., 220.]), cam)


def rays(p, axis, amp, *, rim=False):
    j, k = (axis+1) % 3, (axis+2) % 3
    t = np.linspace(0., 1., 6) if rim else np.linspace(.18, .82, 6)
    u, v = np.meshgrid(t, t)
    u, v = u.ravel(), v.ravel()
    h = 16.*u*(1.-u)*v*(1.-v)
    corner = int(axis == 0)
    normal = (1. if corner else -1.)*p.axes[axis]
    xyz = (p.points()[corner] + np.c_[u, v] @ (p.axes[[j,k]]*p.side[[j,k], None])
           + (amp*h)[:, None]*normal)
    return xyz/xyz[:, 2:], xyz[:, 2], corner


def system(amp):
    p = box()
    rows, depths = [], []
    for axis in range(3):
        r, z, _ = rays(p, axis, amp if axis == 2 else 0.)
        rows.extend(np.c_[r, np.full(len(z), axis)])
        depths.extend(z)
    data = bundle.Interior(np.array([1, 0, 0]), np.asarray(rows),
                           p.cam["fx"]*p.cam["baseline_mm"]/np.array(depths),
                           np.full(len(rows), 5.), (36, 36, 36))
    uv = lines.projection(p.points(), p.cam)
    edges = np.array([(i, j) for i, j, _ in lines.visible(p.points(), p.cam)])
    ids = np.repeat(edges, 3, axis=0)
    t = np.tile([.2, .5, .8], len(edges))[:, None]
    target = uv[:, ids[:, 0]]*(1.-t)+uv[:, ids[:, 1]]*t
    rims = lines.Lines(ids, target, np.ones(len(ids)), None, None, None)
    chart = SimpleNamespace(n=p.axes[0], h=-p.points()[0] @ p.axes[0], cam=p.cam)
    return SimpleNamespace(seed=p, chart=chart, before=uv, data=data), rims


def support_sample(sign=1., second=1.):
    y, x = np.mgrid[70:221:8, 120:291:8]
    uv = np.c_[x.ravel(), y.ravel()]
    u, v = (.04+.92*(uv-uv.min(0))/np.ptp(uv, axis=0)).T
    phi = 16.*u*(1.-u)*v*(1.-v)
    affine = 20. + uv @ [.005, -.003]
    observed = affine[:, None] + (.24*sign*phi)[:, None]*[1., second]
    q = np.rint((observed-1.75)*64.)/64. + 1.75
    return uv, uv-[19, 0], q, u, v, phi, phi*.04


class Surface(unittest.TestCase):
    def test_signed_intersections_and_fixed_edges(self):
        p = box()
        for face in range(3):
            for amp in (-1.2, 0., 1.2):
                r, z, corner = rays(p, face, amp, rim=True)
                result = surface.intersection(p, r, face, corner, amp)
                np.testing.assert_allclose(result.depth, z, atol=1.e-6, rtol=0.)
                border = result.phi.reshape(6, 6)
                np.testing.assert_allclose(border[[0, -1]], 0., atol=1.e-7)
                np.testing.assert_allclose(border[:, [0, -1]], 0., atol=1.e-7)

    def test_implicit_derivatives(self):
        p = box()
        for face in range(3):
            r, _, corner = rays(p, face, 1.1)
            hit = surface.intersection(p, r, face, corner, 1.1)
            def value(d):
                return surface.intersection(p.step(d[:9]), r, face, corner, 1.1+d[-1]).disparity
            ref = np.column_stack([(value(d)-value(-d))/2.e-6 for d in np.eye(10)*1.e-6])
            np.testing.assert_allclose(np.c_[hit.pose_jac, hit.amplitude_jac], ref, atol=1.e-6)

    def test_zero_is_original_plane(self):
        s, _ = system(0.)
        a, b = pg.native(s.seed, s.data, *s.seed.differential())
        r, j, da = surface.native(s.seed, s.data, np.zeros(3), (0, 1, 2))
        np.testing.assert_allclose(a, r, atol=1.e-10)
        np.testing.assert_allclose(b, j, atol=1.e-10)
        self.assertTrue((da >= 0.).all())
        flat = surface.native(s.seed, s.data, [], ())
        np.testing.assert_array_equal(flat[0], a)
        np.testing.assert_array_equal(flat[1], b)

    def test_invalid_or_unobservable_ray(self):
        p = box()
        r, _, _ = rays(p, 2, 0.)
        for q, corner, a in ((r, 1, 0.), (r, 4, 0.), (r, 0, 99.),
                             (np.array([[1., 1., 1.]]), 0, 0.)):
            with self.assertRaises(ValueError):
                surface.intersection(p, q, 2, corner, a)


class Selection(unittest.TestCase):
    def test_two_directions_recover_sign(self):
        for sign in (1., -1.):
            vote = support.detect(*support_sample(sign))
            self.assertEqual(vote["sign"], sign)
            np.testing.assert_allclose(vote["half_mm"], [sign*6.]*2, atol=.15)

    def test_plane_conflict_and_missing_centre(self):
        args = list(support_sample())
        args[2] = np.full_like(args[2], 20.)
        with self.assertRaises(ValueError):
            support.detect(*args)
        with self.assertRaisesRegex(ValueError, "unstable_sign"):
            support.detect(*support_sample(second=-1.))
        args = support_sample()
        with self.assertRaisesRegex(ValueError, "missing_centre_or_rim"):
            support.detect(*(a[args[5] < .6] for a in args))

    def test_affine_confounded(self):
        args = list(support_sample())
        args[-1] = .02 + args[0][:, 0]*.0001
        with self.assertRaisesRegex(ValueError, "weak_holdout"):
            support.detect(*args)

    def test_both_halos(self):
        uv, right = support_sample()[:2]
        for test, train in support.partitions(uv, right):
            for sites, size in ((uv, [11, 11]), (right, [13, 11])):
                d = abs(sites[train, None] - sites[test])
                self.assertTrue((d >= size).any(axis=2).all())

    def test_quantized_half_samples_and_mutation_guard(self):
        cam = box().cam
        centre = np.array([(204.-317.)*740./610., (142.-243.)*740./605., 800.])
        axes = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])
        pose = pg.Pose(centre, axes, np.array([188., 225., 120.]), cam)
        uv = support_sample()[0]
        rays = np.c_[(uv-[317., 243.])/[610., 605.], np.ones(len(uv))]
        prediction = surface.intersection(pose, rays, 2, 0, 6.).disparity
        original = np.rint(64.*(prediction+cam["d_cx"])).astype(np.uint16)
        med = np.zeros((3, 230, 300), np.uint16)
        x, y = uv.T
        med[:, y, x] = original
        ev = SimpleNamespace(observed=(med[0], med[0]>0), med=med, pairs=med>0)
        values = original/64.-cam["d_cx"]
        obs = bundle.Interior(np.zeros(3, int), np.c_[rays, np.full(len(uv), 2)],
                              values, np.ones(len(uv)), (0, 0, len(uv)))
        decisions = support.gather(pose, obs, ev)
        self.assertEqual(decisions[2]["reason"], "selected")
        self.assertEqual(decisions[2]["sign"], 1)
        self.assertEqual(decisions[0]["reason"], "few_half_samples")
        np.testing.assert_array_equal(med[:, y, x], np.tile(original, (3, 1)))
        med[0, y[0], x[0]] += 1
        with self.assertRaisesRegex(ValueError, "not_original_native"):
            support.gather(pose, obs, ev)


class Optimizer(unittest.TestCase):
    def test_schur_matches_full_system(self):
        rng = np.random.default_rng(721)
        for m in range(7, 11):
            j = rng.normal(size=(27, m))
            h, b = j.T @ j + np.eye(m), rng.normal(size=m)
            np.testing.assert_allclose(solver.eliminate(h, b), np.linalg.solve(h, -b), atol=1.e-10)

    def test_matched_plane_and_bow(self):
        s, rims = system(3.)
        with patch.object(refine, "_ridges", return_value=rims):
            problem = solver.Problem(s, None)
            reference = refine._fit(s, None)[0]
            flat, _, _ = problem.solve({})
            curves, keys, amps = problem.solve({2: dict(sign=1, unit_mm=6.)})
        np.testing.assert_allclose(reference.points(), flat.points(), atol=1.e-8)
        self.assertEqual(keys, (2,))
        self.assertGreater(amps[0], 0.)
        self.assertLess(np.linalg.norm(curves.center-s.seed.center),
                        np.linalg.norm(flat.center-s.seed.center))
        self.assertLess(np.linalg.norm(curves.side-s.seed.side),
                        np.linalg.norm(flat.side-s.seed.side))

    def test_absent_anchor(self):
        results, status = solver.trials(None, None, lambda x: self.fail("unexpected proposal"))
        self.assertEqual(results, {})
        self.assertEqual(status["plane"], status["flex"])

    def test_matched_release_and_external_veto(self):
        s, rims = system(3.)
        measured = solver.slabs.System(s.chart, s.seed, s.data, [rims],
                                       np.zeros_like(s.data.code), {}, "synthetic")
        evidence = SimpleNamespace(eyes=None, observed=(None, None))
        anchor = SimpleNamespace(trace={}, evidence=evidence, chart=s.chart,
                                 proposal={}, zones=None)
        face = {2: dict(reason="selected", sign=1, unit_mm=6.)}
        # Only extraction/selection and the unavailable image seam are stubbed.
        # Pose, original flat release objective, geometry and correction are real.
        with (patch.object(solver.slabs, "preparation", return_value=measured),
              patch.object(support, "gather", return_value=face),
              patch.object(refine, "_ridges", return_value=rims),
              patch.object(refine, "_floor_seam", side_effect=ValueError("no_image"))):
            models, info = solver.trials(anchor, anchor, lambda model: model)
            self.assertEqual(set(models), {"plane", "flex"}, info)
            self.assertFalse(models["flex"]["accuracy_verified"])
            self.assertGreater(info["amplitudes_mm"][2], 0.)

            def veto(_):
                raise ValueError("external_veto")
            models, info = solver.trials(anchor, anchor, veto)
            self.assertEqual(models, {})
            self.assertEqual((info["plane"], info["flex"]), ("external_veto",)*2)


class Reporting(unittest.TestCase):
    def test_no_silent_fallback(self):
        anchor, plane = dict(dims=[5., 4., 3.]), dict(dims=[5., 4., 3.1])
        record = contract.row(anchor, dict(plane=plane), dict(plane="used", flex="weak_holdout"))
        self.assertEqual(record["flex_policy"], plane)
        self.assertEqual(record["flex"], dict(reason="weak_holdout"))
        contract.verify_row(record)
        record["flex_policy"] = anchor
        with self.assertRaisesRegex(ValueError, "changed_fallback"):
            contract.verify_row(record)
        with self.assertRaisesRegex(ValueError, "approval_mismatch"):
            contract.row(anchor, dict(flex=plane), dict(plane="none", flex="weak_holdout"))

    def test_signed_vote_and_selection(self):
        anchor, trial = dict(dims=[5., 4., 3.]), dict(dims=[5., 4., 3.1])
        vote = support.detect(*support_sample())
        info = dict(plane="veto", flex="used", faces={"2": vote}, amplitudes_mm={"2": 5.})
        record = contract.row(anchor, dict(flex=trial), info)
        contract.verify_row(record)
        self.assertEqual(record["flat_policy"], anchor)
        self.assertEqual(contract.decisions({"sample": record})["changed_vs_flat"], 1)
        info["amplitudes_mm"]["2"] = -5.
        with self.assertRaisesRegex(ValueError, "no_evidence"):
            contract.verify_row(record)

    def test_counts_distinct_from_common_set(self):
        miss = dict(pass_sides=False, pass_all=False, tight=False)
        full = dict(rel_pct=[.1, .2, .3, .4, .5], pass_sides=True, pass_all=True, tight=True)
        cases = [dict(role="measured", tier=1, a=full, b=miss),
                 dict(role="measured", tier=1, a=full, b=full),
                 dict(role="empty", a=dict(false=False), b=dict(false=False))]
        metrics = contract.compare(cases, "a", "b", {1: 1.})
        self.assertEqual(metrics["models"], 1)
        self.assertEqual(metrics["sides"]["loss"], 1)
        self.assertEqual(metrics["range"]["common"], 1)
        self.assertEqual(metrics["five"]["n"], 2)
        self.assertEqual(contract.compare([], "a", "b", {})["five"]["med_pct"], [])

    def test_driver_syntax_only(self):
        for name in ("predict_flex.py", "score_flex.py"):
            compile((HERE/name).read_bytes(), name, "exec")


if __name__ == "__main__":
    result = unittest.main(exit=False).result
    print(room(synthetic=True))
    raise SystemExit(not result.wasSuccessful())
