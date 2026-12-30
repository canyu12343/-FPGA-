"""Differential tests with three synthetic cuboids and nine independent Q6 maps."""
from synthetic import CAM, model, np, room
from dataclasses import replace
from hashlib import sha256
import json
from statistics import median
import sys
from time import perf_counter
from unittest import TestCase, main

from geometry_v11.v20 import constrained, fast_seal, hd, hd_probe, review_once
from geometry_v11.v20.upright import window


def encode(obj):
    return json.dumps(hd._plain(obj), separators=(",", ":"), allow_nan=False).encode()


def case(name):
    seeds = [model(angle) for angle in (.44, .67, .94)]
    shape = [model(angle, center=(35.2, 24., 1860.)) for angle in (.44, .67, .94)]
    independent = [dict(proposal=m, original_available=True, reason="ok") for m in seeds]
    linked = dict(candidates=list(seeds), reason="ok", stability="ok", transfer="ok")
    fits = dict(shape=dict(candidates=shape), linked=linked)
    if name == "partial":
        independent[0].update(original_available=False, reason="missing_rim")
    if name == "vetoes":
        independent[1].update(proposal=None, original_available=False, reason="not_observed")
        linked.update(stability="changed_face", transfer="missing_transfer")
        linked["candidates"][-1] = model(.94, center=(35., 24., 2290.))
    if name == "empty":
        linked.clear()
        linked.update(candidates=[], reason="missing_shape")
    if name == "pair":
        fits["pair02"] = dict(candidates=[shape[0], shape[2]])
    witness = dict(additional_veto=name in ("identity", "vetoes"), reason="disconnected")
    payload = encode(dict(cam=CAM, fits=fits, independent=independent, continuity=witness))
    return constrained.Plan(payload, sha256(payload).hexdigest()), seeds


def synthesize(seeds):
    """A few isolated projected samples, no saved image or calibrated input."""
    live, originals = [], []
    for i, seed in enumerate(seeds):
        q = np.zeros(hd_probe.HD, np.uint16)
        flags = np.full(q.shape, 2, np.uint8)
        for probe in (hd_probe.prepare_q6(CAM, seed), window.support(seed, CAM)[0]):
            for f in probe.faces:
                q[f.y, f.x] = np.rint(f.expected*64).astype(q.dtype)
        trio = []
        for j in range(3):
            q[0, 0] = 100+i*3+j
            trio.append((np.frombuffer(q.tobytes(), q.dtype).reshape(q.shape),
                         np.frombuffer(flags.tobytes(), flags.dtype).reshape(q.shape)))
        live.append(trio)
        originals.append(review_once.Original(seed, CAM, [dict(disp_q=a, conf=b) for a, b in trio]))
    return live, tuple(originals)


class Evidence(TestCase):
    @classmethod
    def setUpClass(cls):
        room()
        cls.live, cls.proofs = synthesize(case("ok")[1])

    @classmethod
    def tearDownClass(cls):
        del cls.live, cls.proofs

    def compare(self, name, live=None, originals=None):
        plan = case(name)[0]
        payload = self.live if live is None else live
        opts = dict(independent=True, originals=self.proofs if originals is None else originals)
        stats = {}
        left = review_once.review(plan, payload, **opts)
        right = fast_seal.review(plan, payload, stats=stats, **opts)
        self.assertEqual(encode(left), encode(right))
        return right, stats

    def test_success_ordered_failures_and_controls(self):
        for name in ("ok", "empty", "partial", "identity", "vetoes", "pair"):
            with self.subTest(case=name):
                result, stats = self.compare(name)
                self.assertEqual(result["accepted"], name in ("ok", "pair"))
                self.assertEqual(stats["reused"], 2 if name == "vetoes" else 3)
                if name == "vetoes":
                    self.assertEqual(result["detail"]["vetoes"],
                                     ["independent_veto", "changed_face", "missing_transfer",
                                      "live_veto", "disconnected"])

    def test_array_replacement_and_exterior_conflict(self):
        live = [list(g) for g in self.live]
        q, flags = live[1][0]
        live[1][0] = (q.view(), flags)
        result, stats = self.compare("ok", live)
        self.assertTrue(result["accepted"])
        self.assertEqual((stats["reused"], stats["rechecked"]), (2, 1))
        live[1][0] = (np.full_like(q, 6000), flags)
        result, _ = self.compare("ok", live)
        self.assertFalse(result["accepted"])
        frames = result["detail"]["checks"]["linked"][1]["frames"]
        self.assertEqual([r["border"] for r in frames], ["object_continues", "ok", "ok"])

    def test_admission_guards(self):
        plan = case("ok")[0]
        bad = [list(g) for g in self.live]
        bad[2][1] = bad[0][0]
        flags = [list(g) for g in self.live]
        q, c = flags[0][0]
        flags[0][0] = (q, c | 4)
        for fn in (review_once.review, fast_seal.review):
            for item, rows, why in (
                    (plan, bad, "repeated_live"), (plan, flags, "live_q6_flags_only"),
                    (replace(plan, digest="f"*64), self.live, "changed_plan")):
                with self.assertRaisesRegex(ValueError, why):
                    fn(item, rows, independent=True)
            with self.assertRaisesRegex(ValueError, "three_live_sequences_required"):
                fn(plan, self.live, independent=False)
            with self.assertRaisesRegex(ValueError, "wrong_originals"):
                fn(plan, self.live, independent=True, originals=self.proofs[:1])

    def test_no_reuse(self):
        result, stats = self.compare("ok", originals=())
        self.assertTrue(result["accepted"])
        self.assertEqual(stats["rechecked"], 3)


def timing():
    plan, seeds = case("ok")
    live, originals = synthesize(seeds)
    elapsed, stages = [[], []], []
    for turn in range(4):
        pair = [None, None]
        for i in (turn % 2, 1-turn % 2):
            stats = {}
            opts = dict(stats=stats) if i else {}
            fn = (review_once.review, fast_seal.review)[i]
            start = perf_counter()
            pair[i] = fn(plan, live, independent=True, originals=originals, **opts)
            elapsed[i].append(1000.*(perf_counter()-start))
            if i:
                stages.append(stats)
        if encode(pair[0]) != encode(pair[1]):
            raise AssertionError("changed_review")
    print("review median ms", *(round(median(v), 3) for v in elapsed))
    print("fast stages", {k: round(median(r[k] for r in stages), 3) for k in stages[0]})


if __name__ == "__main__":
    bench = "--timing" in sys.argv
    if bench:
        sys.argv.remove("--timing")
    result = main(exit=False).result
    if result.wasSuccessful() and bench:
        room()
        timing()
    print("peak MiB", room())
    raise SystemExit(0 if result.wasSuccessful() else 1)
