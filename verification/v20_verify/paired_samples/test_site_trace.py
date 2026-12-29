"""Synthetic fallback paths through real Patches and Refit constructors."""
import json
from unittest import TestCase, main
from unittest.mock import patch

from test_paired_sites import DTYPE, _cells, _keys, current, model, np, repeatable
from fallback_sites import candidate
from site_trace import _minimum, projection, summary


def setup(*, corrupt=False, missing=None):
    initial = model()
    ev = initial.evidence
    q = ev.observed[0]
    if corrupt:
        # Make just over half the second surface fail .8 px. Keep these
        # observations in the stable mask, including after texture ranking.
        p = initial.engine.patch
        face = p.by_face[1]
        bad = np.random.default_rng(174).permutation(face)[:int(.54*len(face))]
        q[p.y[bad], p.x[bad]] += 96
        ev.med[:] = q
        initial.engine = current.Refit(initial.chart, ev.eyes, *ev.observed, initial.proposal)
    frames = np.zeros((8, *q.shape), dtype=DTYPE)
    frames["disp_q"][:] = q
    frames["conf"][:] = (q > 0).astype("u1")*194
    frames["left"] = frames["raw_left"] = ev.eyes[0]
    frames["right"] = frames["raw_right"] = ev.eyes[1]
    if missing:
        p = initial.engine.patch
        if missing == "band":
            ids = p.regions[1][0]
        else:
            ids = p.by_face[1][::3]
        frames["conf"][:3, p.y[ids], p.x[ids]] = 0
        ev.pairs[1, p.y[ids], p.x[ids]] = False
    frames.flags.writeable = False
    return initial, tuple(frames), repeatable.prospective(initial)


class Trace(TestCase):
    def test_clean_texture_and_exact_minimum(self):
        initial, raw, nominal = setup()
        original = dict(initial.trace)
        out = summary(initial, raw, nominal)
        self.assertEqual(out["route"], "texture")
        self.assertEqual(out["texture_attempt"], "accepted")
        self.assertEqual(out["shared_attempt"], "not_reached")
        self.assertEqual(out["f2_texture_rule"], "selected")
        self.assertTrue(all(type(v) in (int, bool, str, float) or v is None for v in out.values()))
        json.dumps(out, allow_nan=False)
        self.assertEqual(initial.trace, original)
        self.assertIs(candidate(initial, raw, nominal)[0], nominal)
        for rejected in range(1000):
            n = _minimum(rejected)
            self.assertGreaterEqual(n, max(12., .39*(n+rejected)))
            self.assertLess(n-1, max(12., .39*(n-1+rejected)))

    def test_shared_quarter_veto_is_not_a_license_to_reduce(self):
        initial, raw, nominal = setup(missing="band")
        out = summary(initial, raw, nominal)
        self.assertEqual(out["route"], "original")
        self.assertEqual(out["shared_attempt"], "distribution")
        self.assertLess(out["f2_shared_x0_slack"], 0)
        self.assertGreater(out["f2_shared_slack"], 0)
        self.assertGreater(out["f2_first_missing"], 0)
        self.assertEqual(out["texture_attempt"], "not_reached")
        self.assertIs(candidate(initial, raw, nominal)[0], nominal)

    def test_shared_projection_rejection_preserves_original(self):
        initial, raw, nominal = setup(corrupt=True, missing="third")
        out = summary(initial, raw, nominal)
        self.assertTrue(out["shared_distributed"])
        self.assertEqual(out["f2_shared_projection_status"], "projection_fraction")
        self.assertEqual(out["shared_attempt"], "missing_wall_range")
        self.assertEqual(out["route"], "original")
        self.assertIs(candidate(initial, raw, nominal)[0], initial.engine)

    def test_distinguish_weak_texture_from_constructor_rejection(self):
        initial, raw, _ = setup()
        def flat(eye, x, y):
            return np.ones(len(x), np.float32)
        with patch.object(repeatable, "strength", new=flat):
            nominal = repeatable.prospective(initial)
            out = summary(initial, raw, nominal)
            self.assertEqual(out["f2_texture_rule"], "weak_texture")
            self.assertEqual(out["texture_attempt"], "same_as_shared")
            self.assertEqual(out["route"], "shared")
            self.assertIs(candidate(initial, raw, nominal)[0], nominal)
        with patch.object(current.Refit, "__init__", side_effect=ValueError("insufficient_edges")):
            out = summary(initial, raw)
            self.assertEqual(out["texture_attempt"], "insufficient_edges")
            self.assertEqual(out["shared_attempt"], "insufficient_edges")
            self.assertEqual(out["route"], "original")


class Fallback(TestCase):
    def test_ratio_denominator_spans_and_new_challenge(self):
        initial, raw, nominal = setup(corrupt=True)
        out = summary(initial, raw, nominal)
        self.assertEqual(out["route"], "shared")
        self.assertEqual(out["texture_attempt"], "missing_wall_range")
        self.assertEqual(out["f2_texture_projection_status"], "projection_fraction")
        self.assertLess(out["f2_texture_projection_slack"], 0)
        self.assertGreater(out["f2_texture_projection_add"], -out["f2_texture_projection_slack"])
        self.assertEqual(out["f2_texture_projection_rejected"], out["f2_shared_projection_rejected"])
        engine, info = candidate(initial, raw, nominal)
        self.assertTrue(info["changed"], info)
        self.assertEqual(info["short_faces"], 1)
        self.assertGreaterEqual(info["f2_planned"], info["f2_required"])
        ev, p = initial.evidence, initial.engine.patch
        q = ev.observed[0]
        shared = repeatable.shared(ev)
        texture = repeatable.patterned(p, ev.eyes, q, shared)
        keep = shared.copy()
        for face, bands, new in zip(p.by_face, p.regions, engine.patch.by_face, strict=True):
            x, y = p.x[face], p.y[face]
            chosen = np.isin(_keys(p, face), _keys(engine.patch, new))
            keep[y,x] = chosen
            prior = shared[y,x]
            for axis in (x, y):
                self.assertEqual((axis[chosen].min(), axis[chosen].max()),
                                 (axis[prior].min(), axis[prior].max()))
            bx, by = _cells(face, bands)
            bins = 4*bx+by
            self.assertTrue((2*np.bincount(bins[chosen], minlength=16)
                             >= np.bincount(bins[prior], minlength=16)).all())
        self.assertFalse((texture & ~keep).any())
        self.assertFalse((keep & ~shared).any())
        self.assertTrue(repeatable.distributed(p, keep))
        rows = projection(initial, dict(shared=shared, kept=keep))
        for k in p.supported:
            row = rows["kept"][k]
            self.assertEqual(row["rejected"], rows["shared"][k]["rejected"])
            self.assertGreaterEqual(row["accepted"], max(12., .39*row["available"]))
        confidence = raw[-1]["conf"].copy()
        fixed = _keys(engine.patch, engine.patch.by_face[1]).copy()
        with patch.object(current.Refit, "__init__", side_effect=AssertionError("no reselection")):
            self.assertTrue(engine.update(ev.eyes, q.copy(), confidence)["fresh"])
            # A coherent left-eye occluder is still vetoed, even when the
            # incoming Q6 agrees exactly at every retained site.
            obstructed = ev.eyes[0].copy()
            wall = p.by_face[1]
            x, y = p.x[wall], p.y[wall]
            obstructed[y.min():y.max()+1, x.min():x.max()+1] = 0
            with self.assertRaisesRegex(ValueError, "different_surface|changed_surface"):
                engine.update((obstructed, ev.eyes[1]), q.copy(), confidence)
            band = engine.patch.regions[1][0]
            confidence[engine.patch.y[band], engine.patch.x[band]] = 0
            with self.assertRaisesRegex(ValueError, "lost_second_surface"):
                engine.update(ev.eyes, q.copy(), confidence)
        np.testing.assert_array_equal(_keys(engine.patch, engine.patch.by_face[1]), fixed)

    def test_new_refit_failure_does_not_trigger_another_attempt(self):
        initial, raw, nominal = setup(corrupt=True)
        with patch.object(current.Refit, "__init__", side_effect=ValueError("rejected")) as init:
            result, info = candidate(initial, raw, nominal)
        self.assertIs(result, nominal)
        self.assertEqual(info["reason"], "refit_fallback")
        self.assertEqual(init.call_count, 1)


if __name__ == "__main__":
    main(verbosity=2)
