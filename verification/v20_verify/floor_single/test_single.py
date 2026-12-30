"""Numerical controls only. No station, cache, capture or score imports."""
from copy import deepcopy
import json
from types import SimpleNamespace
import unittest

from single_runtime import HERE, free_for_test, room, start
if __name__ == "__main__":
    start(synthetic=True)

import numpy as np
from geometry_v11 import measure
from geometry_v11.joint import lines
from geometry_v11.v20 import floor_single as api
from geometry_v11.v20.floor_single import photometry as p
import floor_record as records


CAM = dict(fx=590., fy=588., cx=320., cy=240., d_cx=-.8, baseline_mm=31.)
N = np.array([.015, -1., -.13])
N /= np.linalg.norm(N)
H = 341.
M = np.array([.5*CAM["baseline_mm"], 0., 0.])
IDS = np.flatnonzero(np.isin(p.X, [80, 100, 160, 180, 440, 460, 520, 540, 580, 600])
                     & (p.Y >= 260) & ((p.Y-260) % 40 == 0))


def box(gap):
    center = np.array([40., 0., 1250.])
    size = np.array([190., 260., 152.])
    center[1] = (.5*size[0]-H+gap-N@center)/N[1]
    x = np.eye(3)[0]-N*N[0]
    x /= np.linalg.norm(x)
    y = np.cross(N, x)
    axes = np.vstack([N, x*.8+y*.6, y*.8-x*.6])
    corners = center+(lines.COEFFICIENTS-.5)@(axes*size[:, None])
    return measure.geometry(size[[1, 2, 0]], corners, CAM)


def exposure(scale, tilt, extra, flat):
    # Sample both integer sensors analytically. Only sixty 15x15 windows
    # are populated, just enough to bracket the subpixel interpolation.
    up = N+np.array([tilt[0], 0., tilt[1]])
    up /= np.linalg.norm(up)
    h = (H+N@M)*scale-up@M
    fx, b = CAM["fx"], CAM["baseline_mm"]
    q = p.expected(CAM, up, h)
    med = np.zeros((480, 640), np.uint16)
    med[p.YY[IDS], p.XX[IDS]] = np.rint(q[IDS]*64.)
    image = np.zeros((480, 640), dtype=[("left", "u1"), ("right", "u1")])
    di, dj = np.mgrid[-7:8, -7:8]
    y = p.Y[IDS, None, None]+di
    for eye, key in enumerate(("left", "right")):
        x = p.X[IDS, None, None]+dj-eye*np.rint(q[IDS, 0]).astype(int)[:, None, None]
        d = CAM["d_cx"]-fx*b/h*(up[0]*(x-CAM["cx"])/fx
                                  +up[1]*(y-CAM["cy"])/CAM["fy"]+up[2])
        m = x+(eye-.5)*d/(1.+eye*up[0]*b/h)
        v = 110.+35.*np.sin(.56*m+.31*y)+23.*np.cos(.86*m-.38*y)
        image[key][y, x] = 128 if flat else np.rint(v*(1.-.12*eye)+8.*eye+extra)
    image.flags.writeable = False
    return image, med


def sample(scale=.989, gap=2.4, tilt=(0., 0.), flat=False, held=None):
    a, q = exposure(scale, tilt, 0., flat)
    b, r = exposure(scale if held is None else held, tilt, 2., flat)
    frames = [a]*4+[b]*4
    med = np.stack([q, q, r])
    ev = SimpleNamespace(med=med, pairs=med > 0, items=(b, a, b))
    state = SimpleNamespace(chart=SimpleNamespace(n=N, h=H, cam=CAM), evidence=ev,
                            trace=dict(floor_observed=True, motion=0.), zones=None)
    return frames, CAM, box(gap), state


def accept(candidate):
    return candidate


class Minimal(unittest.TestCase):
    def setUp(self):
        free_for_test()

    def test_soft_contact_is_not_the_optical_scale(self):
        b = box(2.4)
        floor = api.Contact.build(CAM, N, H, b)
        self.assertAlmostEqual(floor.bottom_depth, H+N@M-2.4)
        for scale in (.989, 1., 1.011):
            candidate = floor.proposal(scale)
            after = np.array(candidate["corners"])
            factor = scale*(H+N@M)/(H+N@M-2.4)
            np.testing.assert_allclose(after, M+factor*(floor.points-M))
            np.testing.assert_allclose(-(after[::2]-M)@N, np.repeat(scale*(H+N@M), 4))
            self.assertAlmostEqual(candidate["volume_cm3"]/b["volume_cm3"], factor**3)
            self.assertAlmostEqual(candidate["rig_range_mm"]/b["rig_range_mm"], factor)
            self.assertNotAlmostEqual(scale, factor)

    def test_both_signs_held_and_paired(self):
        for actual in (.989, 1.011):
            args = sample(actual)
            results, info = api.trials(*args, accept)
            self.assertEqual(set(results), {"contact", "photo"}, info)
            self.assertTrue(info["supported"])
            self.assertAlmostEqual(info["optical"]["floor_scale"], actual, delta=.0007)
            self.assertAlmostEqual(results["photo"]["rig_range_mm"]/
                                   results["contact"]["rig_range_mm"], actual, delta=.0007)
            self.assertLess(len(json.dumps(info, allow_nan=False)), 8192)
            row = records.row(args[2], results, info)
            records.verify(json.loads(json.dumps(row)), CAM)
            self.assertEqual(records.decisions({"a": row})["both"], 1)

    def test_no_texture_preserves_original(self):
        args = sample(flat=True)
        result, info = api.estimate(*args, accept)
        self.assertIs(result, args[2])
        self.assertFalse(info["supported"])
        self.assertEqual(info["methods"], dict(contact="used", photo="low_horizontal_texture"))

    def test_no_new_scale_is_no_policy_change(self):
        args = sample(1.)
        result, info = api.estimate(*args, accept)
        self.assertIs(result, args[2])
        self.assertEqual(info["methods"]["photo"], "unresolved_scale")

    def test_no_marker_or_anchor(self):
        frames, cam, base, _ = sample()
        result, info = api.estimate(frames, cam, base, None, accept)
        self.assertIs(result, base)
        self.assertFalse(info["supported"])
        empty = dict(reason="no_box")
        models, info = api.trials([], CAM, empty, None, accept)
        record = records.row(empty, models, info)
        records.verify(record, CAM)
        self.assertTrue(all("dims" not in record[m] for m in records.ARMS))

    def test_wrong_exposure_and_motion_veto(self):
        frames, cam, base, state = sample()
        out, info = api.trials(frames[::-1], cam, base, state, accept)
        self.assertEqual(out, {})
        self.assertEqual(info["methods"]["photo"], "different_exposure")
        state.trace["motion"] = 2.
        self.assertEqual(api.trials(frames, cam, base, state, accept)[0], {})
        state.trace["floor_observed"] = False
        self.assertEqual(api.trials(frames, cam, base, state, accept)[0], {})

    def test_no_held_q6_cannot_change_box(self):
        args = sample()
        args[-1].evidence.pairs[2] = False
        result, info = api.estimate(*args, accept)
        self.assertIs(result, args[2])
        self.assertEqual(info["methods"]["photo"], "held_native_coverage")

    def test_opposite_half_never_refits(self):
        args = sample(held=1.011)
        result, info = api.estimate(*args, accept)
        self.assertIs(result, args[2])
        self.assertFalse(info["supported"])
        self.assertAlmostEqual(info["optical"]["floor_scale"], .989, delta=.0007)

    def test_ground_roll_and_pitch(self):
        for tilt in ((.0025, 0.), (0., .0013)):
            args = sample(tilt=tilt)
            result, info = api.estimate(*args, accept)
            self.assertIs(result, args[2])
            self.assertTrue(info["methods"]["photo"].startswith("angular_conflict"),
                            info["methods"]["photo"])

    def test_disjoint_grid_and_no_rim_leak(self):
        _, cam, base, state = sample()
        q = p.expected(cam, N, H)
        ids = p.locations(base, cam, q, p.samples(state.evidence, 1))
        for key, x in (("left", p.X[ids]), ("right", p.X[ids]-q[ids, 0])):
            uv = np.asarray(base[key])
            low, high = uv.min(0)-14, uv.max(0)+14
            y = p.Y[ids]
            self.assertTrue(np.all((x < low[0]) | (x > high[0]) | (y < low[1]) | (y > high[1])))
            mask = p.PARITY[ids]
            points = np.c_[x, y]
            delta = abs(points[mask, None]-points[~mask])
            self.assertGreaterEqual(float(delta.max(2).min()), 16.)

    def test_approval_veto_does_not_substitute_contact(self):
        args = sample()
        original = deepcopy(args[2])
        calls = []
        def veto_photo(candidate):
            calls.append(candidate)
            if len(calls) == 2:
                raise ValueError("original_native_veto")
            return candidate
        candidates, info = api.trials(*args, veto_photo)
        self.assertTrue(info["supported"])
        self.assertEqual(info["methods"], dict(contact="used", photo="original_native_veto"))
        row = records.row(args[2], candidates, info)
        records.verify(row, CAM)
        self.assertEqual(row["photo_policy"], original)
        self.assertNotEqual(row["contact_policy"], original)
        self.assertIs(row["photo_policy"], args[2])
        self.assertEqual(args[2], original)

    def test_receipt_changes_rejected(self):
        args = sample()
        candidates, info = api.trials(*args, accept)
        row = records.row(args[2], candidates, info)
        for change in ("factor", "fold", "fallback", "model"):
            other = deepcopy(row)
            if change == "factor":
                other["info"]["factors"]["contact"] *= 1.1
            elif change == "fold":
                other["info"]["optical"]["folds"][0]["gain"] = -1.
            elif change == "fallback":
                other["photo_policy"] = row["refine"]
            else:
                other["photo"]["corners"][0][2] += 1.
            with self.assertRaises(ValueError):
                records.verify(other, CAM)

    def test_report_includes_failures_and_lost_passes(self):
        def item(w, v):
            return dict(rel_pct=[.5, w, .3, v, .2], pass_sides=w < 1.,
                        pass_all=max(w, v) < 1., tight=False)
        fail = dict(pass_sides=False, pass_all=False, tight=False)
        group = [dict(role="measured", tier=1, a=item(.5, 1.), b=item(.6, .8)),
                 dict(role="measured", tier=1, a=item(.8, .5), b=fail),
                 dict(role="earlier", tier=1, a=item(.8, 1.2), b=item(1., 1.3)),
                 dict(role="empty", a={"false": False}, b={"false": False})]
        out = records.outcomes(group, "a", "b", {1: 1.})
        self.assertEqual(out["four"]["n"], 3)
        self.assertEqual(out["five"]["n"], 2)
        self.assertEqual(out["volume"]["gain"], 1)
        self.assertEqual(out["width"]["loss"], 2)
        self.assertEqual(out["five"]["loss"], 1)
        self.assertEqual(out["volume"]["common"], 2)
        self.assertEqual(records.outcomes([], "a", "b", {})["range"]["med_pct"], [])

    def test_driver_syntax_only(self):
        for name in ("predict_floor.py", "score_floor.py"):
            compile((HERE/name).read_bytes(), name, "exec")


if __name__ == "__main__":
    result = unittest.main(exit=False).result
    print(room(synthetic=True))
    raise SystemExit(not result.wasSuccessful())
