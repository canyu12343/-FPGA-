"""Synthetic only. Never import a capture, replay, or scoring entry point."""
from copy import deepcopy
import json
from types import SimpleNamespace
import unittest

from surface_runtime import HERE, free_for_test, room, start
if __name__ == "__main__":
    start(synthetic=True)

import cv2
import numpy as np
import landmarks
import surface_record as records
from geometry_v11 import measure
from geometry_v11.joint import lines
from geometry_v11.v20 import surface_scale as api


CAM = dict(fx=600., fy=587., cx=320., cy=240., baseline_mm=31., d_cx=-.8)
M = np.array([15.5, 0., 0.])
FLOOR = np.array([0., -1., 0.])
BOX = np.array([220., 300., 200.])
FACTOR = 18.6/18.8


def hull(n, height, z, spans, theta=0.):
    x = np.array([1., 0., 0.])-n*n[0]
    x /= np.linalg.norm(x)
    y = np.cross(n, x)
    a, b = np.cos(theta), np.sin(theta)
    axes = np.stack((n, a*x+b*y, a*y-b*x))
    center = M+[0., 0., z]
    center[1] = (.5*spans[0]-height-n@center)/n[1]
    vertices = center+(lines.COEFFICIENTS-.5)@(axes*spans[:, None])
    return measure.geometry(spans[[1, 2, 0]], vertices, CAM)


def synthetic(disparities=(18, 18, 18), change=False, flat=False):
    # Front face z=1000. Integer sensor shift 18 means physical disparity
    # 18.8 for this deliberately nonzero pair of principal-point offsets.
    frames = []
    rng = np.random.default_rng(8201)
    texture = rng.integers(30, 225, (102, 144), dtype=np.int16)
    if flat:
        texture.fill(127)
    for k in range(8):
        if change and k == 6:
            texture = rng.integers(30, 225, texture.shape, dtype=np.int16)
        f = np.full((480, 640), 127, [(x, "u1") for x in ("left", "right", "raw_left", "raw_right")])
        d = disparities[0 if k < 4 else 1 if k < 6 else 2]
        for eye, pos in (("left", 257), ("right", 257-d)):
            noise = 0 if flat else rng.integers(-1, 2, texture.shape, dtype=np.int16)
            f[eye][230:332, pos:pos+144] = texture+noise
            f["raw_"+eye][:] = f[eye]
        for j, name in enumerate(f.dtype.names):
            f[name][0, 0] = 4*k+j
        f.flags.writeable = False
        frames.append(f)
    ev = SimpleNamespace(items=(frames[7], frames[3], frames[7]))
    state = SimpleNamespace(evidence=ev, chart=SimpleNamespace(n=FLOOR, h=180., cam=CAM),
                            trace=dict(floor_observed=True, motion=0.), zones=None)
    return frames, CAM, hull(FLOOR, 180., 1100., BOX), state


def accept(model):
    return model


class Controls(unittest.TestCase):
    def setUp(self):
        free_for_test()

    def test_exact_tilted_lid_and_walls(self):
        n = np.array([.018, -1., -.46])
        n /= np.linalg.norm(n)
        box = hull(n, 780., 1250., np.array([240., 420., 420.]), .38)
        geom = api.Contact.build(CAM, n, 780., box)
        surface = api.corners.Surface(geom)
        self.assertIn(0, surface.views)
        self.assertGreater(len(surface.views), 1)
        for scale in (.992, 1.008):
            new = api.criterion.proposal(geom, scale)
            self.assertAlmostEqual(new["volume_cm3"]/box["volume_cm3"], scale**3)
            for axis, (quad, _) in surface.views.items():
                # Bilinear interpolation in object coordinates, no prediction
                # or inverse depth call from the estimator.
                ids = next(idx for idx, _, q in api.corners.panels(geom.points, CAM)
                           if np.array_equal(quad, q))
                a, b, _, c = np.asarray(new["corners"])[list(ids)]
                p = np.array([a+u*(b-a)+v*(c-a) for u in (.3, .5, .7) for v in (.3, .5, .7)])
                pair = lines.projection(p, CAM).transpose(1, 0, 2)
                sites = surface.locate(pair, np.zeros((2, len(pair), 128)))
                if axis == 0 or axis == 2:
                    self.assertGreater(len(sites.xy), 0)
                self.assertTrue((sites.axis == axis).all())
                np.testing.assert_allclose(sites.displacement, surface.dc*(1./scale-1.), atol=1.e-10)
                self.assertFalse(api.corners.inside(quad.transpose(1, 0, 2), quad).any())

    def test_real_matcher_and_seal_proof(self):
        args = synthetic()
        proposals, info = api.trials(*args, accept, landmarks)
        self.assertEqual(info["reason"], "used", info)
        self.assertAlmostEqual(info["factor"], FACTOR, delta=.0006)
        self.assertLess(len(json.dumps(info, allow_nan=False)), 8192)
        record = records.row(args[2], proposals, info)
        records.verify(json.loads(json.dumps(record)), CAM)
        self.assertEqual(records.decisions({"sample": record})["accepted"], 1)
        for key in ("recheck", "scale", "fallback", "missing"):
            bad = deepcopy(record)
            if key == "recheck":
                bad["info"]["blocks"][2]["cycles"]["n"] = 0
            elif key == "scale":
                bad["info"]["factor"] *= .99
            elif key == "fallback":
                bad["policy"] = bad["refine"]
            else:
                bad["info"]["blocks"].pop()
            with self.assertRaises(ValueError):
                records.verify(bad, CAM)

    def test_relative_sign_and_direction_veto(self):
        q = np.array([[0., 0.], [20., 0.], [40., 0.], [0., 22.], [20., 22.], [40., 22.]])
        sites = api.corners.Sites(np.repeat(q[:, None], 2, axis=1),
                                  np.empty((2, 6, 128)), np.array([0, 0, 1, 0, 0, 1]),
                                  np.array([.17, .17, -.13, .17, .17, -.13]))
        test = api.criterion.statistics(sites, .17)
        with self.assertRaisesRegex(ValueError, "inconsistent_scale"):
            api.criterion.supported(test, .17, test["faces"], train=True)
        sites.displacement.fill(-.17)
        test = api.criterion.statistics(sites, -.17)
        api.criterion.supported(test, -.17, test["faces"], train=True)
        sites.xy[:, 0, 1] += .8
        with self.assertRaisesRegex(ValueError, "vertical_conflict"):
            api.criterion.supported(api.criterion.statistics(sites, -.17), -.17, test["faces"])

    def test_either_independent_recheck_can_refuse(self):
        for disparities, count in (((18, 17, 18), 2), ((18, 18, 17), 3)):
            free_for_test()
            args = synthetic(disparities)
            answer, info = api.estimate(*args, accept, landmarks)
            self.assertIs(answer, args[2])
            self.assertEqual(len(info["blocks"]), count, info)
            self.assertFalse(info["rechecked"])
            self.assertNotIn("factor", info)
            del args

    def test_repeat_geometry_on_different_artwork_fails(self):
        args = synthetic(change=True)
        answer, info = api.estimate(*args, accept, landmarks)
        self.assertIs(answer, args[2])
        self.assertEqual(len(info["blocks"]), 3, info)
        self.assertGreaterEqual(info["blocks"][-1]["check"]["n"], 3)
        self.assertLess(info["blocks"][-1]["cycles"]["n"], 3)

    def test_two_disjoint_rechecks_cannot_pass(self):
        q = np.array([[0., 0.], [20., 0.], [0., 20.], [20., 20.]])
        xy = np.vstack((q, q+[50., 0.]))
        desc = np.eye(8, 128, dtype=np.float32)
        all_sites = api.corners.Sites(np.stack((xy, xy-[16., 0.]), 1),
                                      np.stack((desc, desc)), np.zeros(8, int), np.full(8, .18))
        stream = iter([all_sites, all_sites.take(slice(4)), all_sites.take(slice(4, 8))])
        surface = SimpleNamespace(dc=18., observe=lambda *unused: next(stream))
        audit = {}
        with self.assertRaisesRegex(ValueError, "lost_common_sites"):
            api.criterion.estimate(surface, list(range(8)), landmarks, audit)
        self.assertEqual(audit["repeated"], 0)

    def test_abstentions_and_regressions_stay_in_denominator(self):
        ok = dict(rel_pct=[.1]*5, pass_sides=True, pass_all=True, tight=True)
        bad = dict(rel_pct=[.1, 1.5, .1, 2., .1], pass_sides=False, pass_all=False, tight=False)
        no = dict(reason="lost", pass_sides=False, pass_all=False, tight=False)
        records_in = [dict(role="measured", tier=1, refine=ok, policy=bad),
                      dict(role="earlier", tier=1, refine=no, policy=no),
                      dict(role="empty", refine=dict(false=False), policy=dict(false=False))]
        diff = records.outcomes(records_in, "refine", "policy", {1: 1.})
        self.assertEqual((diff["sides"]["n"], diff["five"]["n"], diff["false"]), (2, 1, 0))
        self.assertTrue(all(diff[key]["loss"] == 1
                            for key in ("width", "volume", "sides", "four", "five")))

    def test_refusal_replay_and_flat(self):
        args = synthetic(flat=True)
        frames, cam, box, state = args
        answer, info = api.estimate(*args, accept, landmarks)
        self.assertIs(answer, box)
        self.assertEqual(info["reason"], "sparse_interior")
        frames[6] = frames[5]
        answer, info = api.estimate(*args, accept, landmarks)
        self.assertEqual(info["reason"], "repeated_exposure")
        self.assertIs(answer, box)
        state.trace["motion"] = 2.
        self.assertEqual(api.estimate(*args, accept, landmarks)[1]["reason"], "nonstatic_view")
        original = {"reason": "missing_hull"}
        answer, info = api.estimate(frames, cam, original, None, None, None)
        self.assertIs(answer, original)
        records.verify(records.row(original, {}, info), CAM)

    def test_original_validator_has_last_word(self):
        def refuse(model):
            raise ValueError("new_depth_conflict")
        args = synthetic()
        answer, info = api.estimate(*args, refuse, landmarks)
        self.assertTrue(info["rechecked"])
        self.assertEqual(info["reason"], "new_depth_conflict")
        self.assertIs(answer, args[2])
        records.verify(records.row(args[2], {}, info), CAM)

    def test_source_only(self):
        self.assertEqual(cv2.getNumThreads(), 1)
        self.assertEqual(landmarks.__file__, str(HERE.parent/"background/landmarks.py"))
        for f in HERE.glob("*.py"):
            compile(f.read_bytes(), str(f), "exec")


if __name__ == "__main__":
    result = unittest.main(exit=False)
    print(room(synthetic=True))
    raise SystemExit(not result.result.wasSuccessful())
