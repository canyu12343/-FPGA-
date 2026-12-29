"""Small synthetic VGA projections and a packed eight-frame fixture, with no IO."""
import os
for key in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS",
            "NUMBA_NUM_THREADS", "OPENCV_FOR_THREADS_NUM"):
    os.environ[key] = "1"
os.environ["OPENCV_OPENCL_RUNTIME"] = "disabled"

import json
from pathlib import Path
import sys
from types import SimpleNamespace as NS
from unittest import TestCase, main
from unittest.mock import patch

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3]/"software"/"host_pc"))
from geometry_v11 import measure, panels
from geometry_v11.joint import lines
from paired_sites import DTYPE, _cells, _choose, _cross, _keys, _texture, candidate, current, repeatable

cv2.setNumThreads(1)
CAM = dict(fx=500., fy=500., baseline_mm=55., cx=320., cy=240., d_cx=1.)


def model(length=56.):
    """Two independently projected walls. No intensity or stereo file reads."""
    size = np.array([76., length, 47.])
    root = np.sqrt(.5)
    axes = np.array([[0., -1., 0.], [root, 0., root], [-root, 0., root]])
    corners = (lines.COEFFICIENTS-.5) @ (axes*size[:, None]) + [25., 0., 850.]
    proposal = dict(measure.geometry(size[[1,2,0]], corners, CAM), method="walls")
    views = lines.projection(corners, CAM)
    eyes = np.full((2, 480, 640), 25, np.uint8)
    q = np.zeros((480, 640), np.uint16)
    rng = np.random.default_rng(497)
    for i, face in enumerate(([0, 1, 5, 4], [0, 1, 3, 2]), 1):
        for eye in range(2):
            mask = np.zeros_like(q, dtype=np.uint8)
            cv2.fillConvexPoly(mask, np.rint(views[eye, face]*32).astype("i"), 1, shift=5)
            y, x = np.nonzero(mask)
            eyes[eye, y, x] = i*100 + rng.integers(-9, 10, len(x))
            if not eye:
                rays = panels.rays(np.c_[x, y], CAM)
                disparity = (CAM["fx"]*CAM["baseline_mm"]*(rays @ axes[i]) /
                             (corners[0] @ axes[i]) + CAM["d_cx"])
                q[y, x] = np.rint(64.*disparity).astype("u2")
    ev = NS(eyes=tuple(eyes), observed=(q, q > 0), med=np.stack([q]*3),
            pairs=np.stack([q > 0]*3))
    chart = NS(cam=dict(CAM))
    base = current.Refit(chart, ev.eyes, *ev.observed, proposal)
    return NS(evidence=ev, engine=base, chart=chart, proposal=proposal,
              trace=dict(local_certified=True, refinement="refine"))


def fixture(length=56., fallback=()):
    initial = model(length)
    texture = repeatable.prospective(initial)
    ev, old, whole = initial.evidence, texture.patch, initial.engine.patch
    q = ev.observed[0]
    frames = np.zeros((8, *q.shape), dtype=DTYPE)
    frames["left"] = frames["raw_left"] = ev.eyes[0]
    frames["right"] = frames["raw_right"] = ev.eyes[1]
    frames["disp_q"] = q
    frames["conf"] = (q > 0).astype("u1") * 194
    # All full, first-four and last-four upper medians are still exactly q.
    # The old full-median strength gives every site eight votes (<=16).
    # A narrow texture site has two first-half hits (<=15), a reserve four.
    for k, face, prior in zip(whole.supported, whole.by_face, old.by_face, strict=True):
        if k in fallback:
            x, y = whole.x[face], whole.y[face]
            pattern = [-16, -16, 0, 16]
        else:
            x, y = old.x[prior], old.y[prior]
            pattern = [-16, 0, 0, 16]
        for i, delta in enumerate(pattern):
            frames[i]["disp_q"][y, x] = q[y, x].astype(int) + delta
    frames.flags.writeable = False
    return initial, tuple(frames), texture


class Voting(TestCase):
    def test_cropped_texture_equals_full_rule(self):
        eyes = np.random.default_rng(172).integers(0, 256, (2, 66, 142), dtype="u1")
        x, y = np.array([29, 32, 99, 83, 57, 103]), np.array([7, 31, 52, 35, 16, 29])
        ix = x - np.array([24, 25, 22, 26, 30, 17])
        expected = np.minimum(repeatable.strength(eyes[0], x, y),
                              repeatable.strength(eyes[1], ix, y))
        np.testing.assert_array_equal(_texture(eyes, x, y, ix), expected)

    def test_q6_boundaries_strong_flags_and_bidirectionality(self):
        a = np.zeros((8, 1, 7), dtype=DTYPE)
        med = np.full((3, 1, 7), 1000, dtype="u2")
        q, c = a["disp_q"][:, 0], a["conf"][:, 0]
        q[:] = 1000
        c[:] = 194
        q[:4, 0] = [985, 1000, 1000, 1015]
        q[:4, 1] = q[4:, 2] = [984, 1000, 1000, 1016]
        c[4:, 3] = [194, 210, 130, 66]
        q[:4, 4] = [0, 6144, 65535, 1000]
        c[:4, 5] = [192, 194, 194, 194]
        # First half has median 1015. The second must be compared to 1015.
        q[:4, 6] = [1015]*4
        q[4:, 6] = [985, 985, 1000, 1000]
        med[[0, 1], 0, 6] = 1015
        pos = np.arange(7)
        out = _cross(a, med, np.zeros_like(pos), pos)
        np.testing.assert_array_equal(out, [4, 2, 2, 1, 1, 3, 2])
        med[1, 0, 0] = 999
        with self.assertRaisesRegex(ValueError, "inconsistent_burst_median"):
            _cross(a, med, np.zeros_like(pos), pos)

    def test_texture_breaks_ties_and_equal_votes_never_reselect(self):
        y, x = np.indices((8, 8)).reshape(2, -1)
        labels = np.array([x//2, y//2])
        prior = x % 2 == 0
        ok = np.ones_like(prior)
        votes = np.full(len(x), 2)
        texture = np.arange(len(x), dtype=float)
        no_change, why = _choose(prior, labels, x, y, ok, votes, texture)
        self.assertEqual(why, "no_gain")
        self.assertIs(no_change, prior)
        votes[[18, 19, 26, 27]] = [3, 4, 4, 4]
        selected, why = _choose(prior, labels, x, y, ok, votes, texture)
        self.assertEqual(why, "changed")
        self.assertEqual(selected[[18, 19, 26, 27]].tolist(), [False, False, True, True])
        ok[27] = False
        selected, _ = _choose(prior, labels, x, y, ok, votes, texture)
        self.assertFalse(selected[27])


class Candidate(TestCase):
    def assertSameFootprints(self, whole, old, new):
        self.assertEqual(new.supported, old.supported)
        for face, bands, before, after in zip(whole.by_face, whole.regions, old.by_face,
                                               new.by_face, strict=True):
            self.assertEqual(len(before), len(after))
            if len(face) == 600:
                np.testing.assert_array_equal(_keys(new, after), _keys(old, before))
                continue
            bx, by = _cells(face, bands)
            cells = 4*bx+by
            def counts(patch, ids):
                mask = np.isin(_keys(whole, face), _keys(patch, ids))
                self.assertEqual(mask.sum(), len(ids))
                return np.bincount(cells[mask], minlength=16)
            np.testing.assert_array_equal(counts(old, before), counts(new, after))
            for a, b in ((old.x[before], new.x[after]), (old.y[before], new.y[after])):
                self.assertEqual((a.min(), a.max()), (b.min(), b.max()))

    def test_real_refit_address_contract_and_current_failure(self):
        initial, raw, texture = fixture()
        old, full = texture.patch, initial.engine.patch
        self.assertTrue(initial.trace["texture_probes"])
        snap = (old.x.copy(), old.y.copy(), full.x.copy(), full.y.copy(), dict(initial.trace))
        new, info = candidate(initial, raw, texture)
        self.assertTrue(info["changed"], info)
        self.assertEqual(info["changed_faces"], 2)
        self.assertGreater(info["replaced"], 0)
        self.assertEqual(info["min_vote_gain"], 2*info["replaced"])
        # Full-median strength cannot distinguish any of these addresses.
        q = initial.evidence.observed[0]
        words = np.stack([r["disp_q"][full.y, full.x] for r in raw]).astype(int)
        np.testing.assert_array_equal((abs(words-q[full.y, full.x]) <= 16).sum(0), 8)
        self.assertTrue(all(type(v) in (bool, int, str, float) for v in info.values()))
        json.dumps(info, allow_nan=False)
        self.assertSameFootprints(full, old, new.patch)
        for a, b in zip(snap[:4], (old.x, old.y, full.x, full.y), strict=True):
            np.testing.assert_array_equal(a, b)
        self.assertEqual(snap[4], initial.trace)
        self.assertIs(type(new), current.Refit)
        c = raw[-1]["conf"].copy()
        counts = new.patch.measure(q, c)[2]
        self.assertEqual(counts, list(map(len, new.patch.by_face)))
        self.assertTrue(new.update(initial.evidence.eyes, q, c)["fresh"])
        # A fresh loss must be returned by the unmodified runtime method.
        lost = new.patch.by_face[0]
        c[new.patch.y[lost], new.patch.x[lost]] = 0
        with self.assertRaisesRegex(ValueError, "lost_second_surface"):
            new.update(initial.evidence.eyes, q, c)

    def test_fallback_one_face_and_preserve_dense(self):
        initial, raw, texture = fixture(fallback=(1,))
        engine, info = candidate(initial, raw, texture)
        self.assertEqual(info["face_1"], "cross_coverage")
        self.assertEqual(info["face_2"], "changed")
        self.assertSameFootprints(initial.engine.patch, texture.patch, engine.patch)
        old, new = texture.patch, engine.patch
        np.testing.assert_array_equal(_keys(old, old.by_face[0]), _keys(new, new.by_face[0]))
        del initial, raw, texture, engine
        initial, raw, texture = fixture(length=135.)
        engine, info = candidate(initial, raw, texture)
        self.assertIn("dense", (info["face_1"], info["face_2"]))
        self.assertTrue(info["changed"], info)
        self.assertSameFootprints(initial.engine.patch, texture.patch, engine.patch)

    def test_reject_unsafe_inputs_and_do_not_retry(self):
        initial, raw, texture = fixture()
        with self.assertRaisesRegex(ValueError, "read_only_burst"):
            candidate(initial, raw[:7], texture)
        with self.assertRaisesRegex(ValueError, "read_only_burst"):
            candidate(initial, (*raw[:7], raw[-1].copy()), texture)
        initial.trace["local_certified"] = False
        with self.assertRaisesRegex(ValueError, "uncertified_tracking"):
            candidate(initial, raw, texture)
        initial.trace["local_certified"] = True
        with patch.object(current.Refit, "__init__", side_effect=ValueError("missing_wall_range")) as init:
            engine, info = candidate(initial, raw, texture)
            self.assertIs(engine, texture)
            self.assertEqual(info["reason"], "refit_fallback")
            self.assertEqual(init.call_count, 1)
            self.assertFalse(info["changed"])
            self.assertEqual(info["face_1"], "plan_reverted")

    def test_both_fallback_identity_no_second_constructor(self):
        initial, raw, texture = fixture(fallback=(1, 2))
        with patch.object(current.Refit, "__init__", side_effect=AssertionError("rebuild")):
            result, info = candidate(initial, raw, texture)
            self.assertIs(result, texture)
            self.assertEqual(info["reason"], "no_face_change")
            self.assertEqual(info["replaced"], 0)
            self.assertEqual(info["face_1"], info["face_2"])


if __name__ == "__main__":
    main(verbosity=2)
