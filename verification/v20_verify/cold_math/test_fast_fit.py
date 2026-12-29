"""Standalone one-thread synthetic trial with small generated fixtures."""
from contextlib import nullcontext
from functools import partial
from pathlib import Path
from statistics import median
import site
import sys
from time import perf_counter_ns
from types import SimpleNamespace
import unittest

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent/"real_rim"), str(HERE.parent/"reentry"),
                str(HERE.parent/"scale_axis"), str(HERE.parents[2]/"software/host_pc")]
if __name__ == "__main__":
    import memory_guard
    memory_guard.LIMIT = 240*memory_guard.MiB
    memory_guard.restrict()
    if sys.flags.no_user_site:
        sys.path.append(site.getusersitepackages())

import numpy as np
import cv2
if __name__ == "__main__":
    cv2.setNumThreads(1)

import test_fast_rim as rim
import test_paired_scale as stereo
from geometry_v11.optics import anchor
from geometry_v11.v19 import track_seed
from geometry_v11.v19.work_cut import Retired
from geometry_v11.v20.reentry import fast_rim
import fast_fit


def cases():
    chart, eyes, _, row, q = rim.fixture()
    yield chart, eyes, q, np.ones_like(q, bool), row[2]
    for angle in (.0, .1, -.12):
        _, _, state, _ = stereo._scene(tilt=angle)
        yield state.chart, state.evidence.eyes, *state.evidence.observed, state.proposal


def compare(a, b, piece):
    if a.tobytes() != b.tobytes():
        where = np.argwhere(a.view("u8") != b.view("u8"))
        first = tuple(map(int, where[0]))
        raise AssertionError((piece, a.shape, len(where), first, a[first].hex(), b[first].hex()))


def timing(candidate):
    stats = [[], []]
    single = [[], []]
    for index, args in enumerate(cases()):
        for repeat in range(3):
            for path in (repeat%2, 1-repeat%2):
                with candidate() if path else nullcontext():
                    op = anchor.Linearization(*args[:-1], np.asarray(args[-1]["corners"]))
                    probes = np.random.default_rng(400+index).normal(size=(15, 9))*.08
                    before = perf_counter_ns()
                    for x in probes:
                        op.value(x)
                    single[path].append((perf_counter_ns()-before)/len(probes)/1.e6)
                    before = perf_counter_ns()
                    try:
                        anchor.adjust(*args, require_two_walls=True)
                    except ValueError:
                        pass
                    stats[path].append((perf_counter_ns()-before)/1.e6)
    for label, details in (("value", single), ("adjust", stats)):
        print(label, "ms across fixtures, reference / candidate",
              *(round(median(series), 4) for series in details))


class FastFit(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        trial = fast_fit.trial()
        cls.candidate = staticmethod(trial.__enter__())
        cls.addClassCleanup(trial.__exit__, None, None, None)

    def test_rows(self):
        rng = np.random.default_rng(2303)
        for args in cases():
            values = [np.zeros(9), *(.3*rng.normal(size=(13, 9)))]
            params = *args[:-1], np.asarray(args[-1]["corners"])
            original = anchor.Linearization(*params)
            with self.candidate():
                new = anchor.Linearization(*params)
            end = 2*len(original.edges.edges)
            for x in values:
                for name, ref, got in zip(("residual", "jac"), original.value(x), new.value(x)):
                    compare(ref[:end], got[:end], name+"_optical")
                    compare(ref[end:-13], got[end:-13], name+"_native")
                    compare(ref[-13:], got[-13:], name+"_prior")

    def test_adjust(self):
        def solve(args):
            try:
                return anchor.adjust(*args, require_two_walls=True)
            except ValueError as exc:
                return str(exc)

        successful = 0
        for args in cases():
            old = solve(args)
            with self.candidate():
                new = solve(args)
            rim.compare(self, old, new)
            successful += not isinstance(old, str)
        self.assertGreaterEqual(successful, 2)

    def test_original_selector_and_retirement(self):
        chart, eyes, columns, row, q = rim.fixture()
        ev = SimpleNamespace(eyes=eyes, observed=(q, np.ones_like(q, bool)))
        probes = SimpleNamespace(accumulate=lambda *args: columns, hypotheses=lambda *args: [row])
        frames = [dict(disp_q=q, conf=np.full(q.shape, 194, "u1")) for _ in range(8)]

        def run(stop=None):
            stages = []
            def checkpoint(stage):
                stages.append(stage)
                if stage == stop:
                    raise Retired(stage)
            try:
                result = track_seed.pairs(chart, ev, frames, probes=probes, checkpoint=checkpoint,
                                          extra=partial(fast_rim.candidates, checkpoint=checkpoint))
            except Retired:
                self.assertEqual(stages[-1], stop)
                return stages, None
            self.assertIsNone(stop)
            return stages, result

        for stage in (None, "side_fit", "rim_angle", "witness"):
            old = run(stage)
            with self.candidate():
                new = run(stage)
            rim.compare(self, old, new)


if __name__ == "__main__":
    try:
        if sys.argv[1:] == ["--timing"]:
            with fast_fit.trial() as candidate:
                timing(candidate)
        else:
            unittest.main()
    finally:
        print(memory_guard.peak())
