"""Guarded, generated VGA evidence only. No capture, replay or compilation."""
import ast
from hashlib import sha256
import inspect
import json
import os
import pickle
from statistics import median
import sys
import threading
from time import perf_counter_ns
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import weakref

if __name__ == "__main__":
    import limits
    limits.start()
    import cv2
    cv2.setNumThreads(1)
    import numpy as np
    from geometry_v11.optics import native
    from geometry_v11.panels import Rejected
    from geometry_v11.v20.reentry import cold_math, ground, floor_overlap as trial
    from geometry_v11.v20.reentry.cold_math.tiles import Sampler


CAM = dict(fx=512., fy=512., cx=320., cy=240., baseline_mm=60., d_cx=.25)


def fixture(step=4, *, offset=0, misses=(), thin=False):
    # d-cx = 16 + 16*(y-240)/512, exactly representable at Q6 precision.
    # Keep both half masks independent. The full mask can be sparser.
    q = np.empty((3, 480, 640), dtype=np.uint16)
    q[:] = (1040 + 2*(np.arange(480)-240))[:, None]
    q[1] -= offset
    q[2] += offset
    pairs = np.zeros_like(q, dtype=bool)
    pairs[0, 240::4, ::4] = True
    pairs[1:, 240::step, ::step] = True
    if thin:
        # 108 occupied cells, but only one pixel between the two vote rows.
        pairs[2] = False
        pairs[2, 251:253, :] = True
    for slot in misses:
        pairs[slot] = False
    return SimpleNamespace(med=q, pairs=pairs)


def inputs(ev):
    return [(a.flags.writeable, sha256(memoryview(a)).digest()) for a in (ev.med, ev.pairs)]


def solve(ev, parallel, motion=.25):
    limits.check()
    trace = {}
    sampler = Sampler(kernels.tile_votes, trace)
    call = trial.fit if parallel else ground.fit
    start = perf_counter_ns()
    try:
        chart, stats = call(ev, CAM, motion, numeric=sampler)
    except Rejected as error:
        elapsed = (perf_counter_ns() - start)/1.e6
        result = ("refused", str(error))
    else:
        elapsed = (perf_counter_ns() - start)/1.e6
        result = ("ok", vars(chart), stats)
    audit = trace.pop("floor_overlap", None)
    if 0. <= motion <= 1. and trace.get("ground_backend") != "native":
        raise AssertionError(("native_tile_votes_required", trace))
    # Encode generated in-process values only. No serialization to disk or loads.
    status = ("ok",) if result[0] == "ok" else result
    return status, pickle.dumps((result, trace), 5), elapsed, audit


@unittest.skipUnless(__name__ == "__main__", "invoke this script directly under the Win64 guard")
class Floor(unittest.TestCase):
    def setUp(self):
        limits.check()
        flags = patch.dict(os.environ, {trial.SWITCH: "1"})
        flags.start()
        self.addCleanup(flags.stop)

    def tearDown(self):
        self.assertFalse(any(t.name == "e99-floor-half" for t in threading.enumerate()))
        limits.check()

    def pair(self, ev, expected=("ok",), *, motion=.25, fallback=None):
        before = inputs(ev)
        status, reference, _, _ = solve(ev, False, motion)
        self.assertEqual(status, expected)
        other, observed, _, audit = solve(ev, True, motion)
        self.assertEqual(other, expected)
        self.assertEqual(reference, observed)
        self.assertEqual(before, inputs(ev))
        self.assertEqual(audit["active"], fallback is None, audit)
        self.assertEqual(audit["reason"], fallback or "parallel")
        self.assertTrue(audit["drained"])
        self.assertGreater(audit["wall_ms"], 0.)

    def test_reference_statements(self):
        def statements(fn):
            return [ast.dump(node) for node in ast.parse(inspect.getsource(fn)).body[0].body]

        self.assertTrue(trial._compatible())
        original = statements(ground.fit)
        build = statements(trial._geometry.table)
        finish = statements(trial._geometry.finish)
        self.assertEqual(original[original.index(finish[0]):],
                         [finish[0], *build[:-1], *finish[2:]])

    def test_same_plane_and_independent_noise(self):
        self.pair(fixture(), motion=0.)
        self.pair(fixture(step=2, offset=8), motion=1.)

    def test_temporal_conflict(self):
        self.pair(fixture(offset=64), ("refused", "inconsistent_floor"))

    def test_ordered_vetoes(self):
        # All three jobs fail with different reasons. Remove them in order.
        ev = fixture(misses=(0, 1), thin=True)
        self.pair(ev, ("refused", "moved_surface"), motion=1.01, fallback="motion_gate")
        self.pair(ev, ("refused", "sparse_confirmed_floor"))
        self.pair(fixture(misses=(0,), thin=True), ("refused", "poor_sample_span"))
        self.pair(fixture(misses=(0,)), ("refused", "too_few_floor_returns"))

    def test_disabled_and_resource_fallback(self):
        with patch.dict(os.environ, {trial.SWITCH: "0"}):
            self.pair(fixture(), fallback="disabled")
        with patch.dict(os.environ, {"OPENBLAS_NUM_THREADS": "2"}):
            self.pair(fixture(), fallback="blas_threads")
        with self.assertRaisesRegex(RuntimeError, "expired_ground_trial"):
            trial.fit(fixture(), CAM, 0., numeric=Sampler(None, {}))

    def test_no_mutation_or_new_image(self):
        ev = fixture()
        for a in (ev.med, ev.pairs):
            b = trial._read_only(a)
            self.assertTrue(np.shares_memory(a, b) and a.flags.writeable)
            self.assertFalse(b.flags.writeable)

    def test_release_on_refusal(self):
        ev = fixture(misses=(0, 1), thin=True)
        refs = [weakref.ref(ev.med), weakref.ref(ev.pairs)]
        status, _, _, audit = solve(ev, True)
        self.assertEqual(status, ("refused", "sparse_confirmed_floor"))
        self.assertTrue(audit["active"] and audit["drained"])
        del ev
        self.assertTrue(all(ref() is None for ref in refs))

    def test_drain_on_independent_failures(self):
        release, done = threading.Event(), threading.Event()
        audit = {}

        def first():
            try:
                if not release.wait(2.):
                    raise TimeoutError("owner_never_started")
                raise ValueError("first")
            finally:
                done.set()

        def second():
            release.set()
            raise RuntimeError("second")

        def build():
            raise ValueError("table")

        a, b, full = trial._prepare(first, second, build, audit)
        self.assertTrue(done.is_set() and audit["drained"])
        for task, kind, reason in ((a, ValueError, "first"), (b, RuntimeError, "second"),
                                   (full, ValueError, "table")):
            with self.assertRaisesRegex(kind, reason):
                task.result()
            task.release()


def timing():
    for step in (4, 2):
        ev = fixture(step=step, offset=8)
        before = inputs(ev)
        reference, pairs = None, []
        for i in range(5):  # One unreported warm-up pair, then AB BA AB BA.
            times = {}
            for path in ((False, True) if i % 2 else (True, False)):
                status, encoded, ms, report = solve(ev, path)
                if reference is None:
                    reference = encoded
                if status != ("ok",) or encoded != reference or inputs(ev) != before:
                    raise AssertionError(("non_identical_result", step, i, path, status))
                if path:
                    if not (report["active"] and report["drained"]):
                        raise AssertionError(("trial_not_active", report))
                    audit = report
                times[path] = ms
            if i:
                pairs.append(dict(order="AB" if i % 2 else "BA", serial_ms=times[False],
                                  parallel_ms=times[True], saved_ms=times[False]-times[True],
                                  stages=audit))
        print(json.dumps(dict(source="generated_q6", stride=step, pairs=pairs,
                              result_sha256=sha256(reference).hexdigest(),
                              median_paired_ms=median(p["saved_ms"] for p in pairs),
                              cumulative_peak_mib=limits.check()), allow_nan=False))


if __name__ == "__main__":
    if sys.argv[1:] not in ([], ["--timing"]):
        raise SystemExit("usage: python -s -B test_floor.py [--timing]")
    if not native.connect() or (kernels := cold_math.load()) is None:
        raise SystemExit("prebuilt_verified_rays_and_cold_math_required")
    print(json.dumps(dict(cores=limits.core_split.ids(limits.mask), priority="idle",
                          ground=trial.GROUND_SHA256, rays=native.bridge.sha(native.SO),
                          cold_math=cold_math.digest(cold_math.artifacts()[0]))))
    try:
        suite = unittest.defaultTestLoader.loadTestsFromTestCase(Floor)
        if not unittest.TextTestRunner(verbosity=2).run(suite).wasSuccessful():
            raise SystemExit(1)
        if sys.argv[1:] == ["--timing"]:
            with patch.dict(os.environ, {trial.SWITCH: "1"}):
                timing()
    finally:
        print(json.dumps(dict(process_peak_mib=limits.memory.peak())))
