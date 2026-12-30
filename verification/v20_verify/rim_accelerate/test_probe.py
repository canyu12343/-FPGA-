"""Small generated differential tests. No acquisition, input files or deployment writes."""
from contextlib import ExitStack
from pathlib import Path
import sys
from statistics import median
from time import perf_counter_ns
from types import SimpleNamespace as NS
import unittest

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent), str(HERE.parents[2]/"software/host_pc")]
from rim_accelerate import budget

if __name__ == "__main__":
    budget.reserve()

from rim_batch.test_batch import exact, scene
from rim_accelerate import angles, probe, vga
from geometry_v11 import field_corner, measure
from geometry_v11.joint import bundle, uprights
from geometry_v11.optics import native
from geometry_v11.v19 import cold_kernel, cold_seed, cold_sides, track_seed
from geometry_v11.v19.work_cut import Retired, uninterrupted
from geometry_v11.v20.reentry import cold_math, parallel_nomination as pn, rim_seed
import cv2
import numpy as np

TIMING = False


def check():
    if __name__ == "__main__":
        return budget.check()


class Differential(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        check()
        cls.lib = cold_math.load()
        if not native.connect() or not cold_kernel.library() or cls.lib is None:
            raise RuntimeError("requires_registered_local_vga_kernels")
        stack = ExitStack()
        cls.addClassCleanup(stack.close)
        cls.fast = stack.enter_context(probe.trial())

    def setUp(self):
        check()

    def test_stable_tile_medians(self):
        rng = np.random.default_rng(93)
        for left, top in ((0, 0), (599, 438)):
            y, x = np.indices((42, 41)).reshape(2, -1).astype("i8")
            x += left
            y += top
            for rate in (0., .08, .4, 1.):
                good = rng.random(len(x)) < rate
                err = rng.choice(np.array([-.5, -.1, -0., 0., 0., .3, .3]), len(x))
                key = (y//7)*92+x//7
                order = np.lexsort((err, key))
                order = order[good[order]]
                _, begin, count = np.unique(key[order], return_index=True, return_counts=True)
                take = count >= 3
                exact(self, order[begin[take]+count[take]//2],
                      self.fast.tiles.subset(x, y, err, good))

    def test_rows_and_observations(self):
        base, _, planes = scene()
        q, valid = planes[:2]
        for h, data in ((190., q), (190., np.full_like(q, 314)), (465., np.full_like(q, 5694))):
            chart = native.Chart((base.n, h), base.cam)
            a = cold_sides.accumulate(cold_seed.Nomination(chart), data, valid)
            b = vga.accumulate(cold_seed.Nomination(chart), data, valid)
            exact(self, vars(a), vars(b))
        p = field_corner.Profile(-110., 0., 110., 38., np.pi/4.)
        cr = np.array(base.box(p, 232.)["corners"])
        for val in (valid, valid & (np.indices(valid.shape, dtype="i2")[1] % 5 != 0)):
            args = base.cam, cr, q, val
            exact(self, vars(bundle.quantized_observations(*args)),
                  vars(self.fast.tiles.observations(*args)))

    def test_seven_angles(self):
        chart, cols, _ = scene()
        rng = np.random.default_rng(101)
        checked = 0
        for n in (6, 15, 32, 71, 129, 257, 384):
            x = np.linspace(-85., 85., n)
            for a in (.02, .66, 1.2, 1.51):
                pr = field_corner.Profile(-110., 0., 110., 38., np.float64(a))
                d = pr.at(x, chart.F)+rng.normal(0., .025, n)
                cols = uprights.Columns(x, d*chart.h/chart.B, d, np.full(n, 50., "f"), np.full(n, 232.))
                mode = uprights.Mode(38., 232., np.arange(n), (-85., 85.), 1.)
                args = chart, cols, mode, pr
                a1, a2 = list(rim_seed.orientations(*args)), list(angles.orientations(*args))
                exact(self, a1, a2)
                checked += len(a1)
        self.assertGreater(checked, 10)

    def test_refusals_and_retirement(self):
        chart, _, planes = scene()
        for where in ("start", "rim_mode", "rim_angle", "side_fit"):
            logs = []
            for fn in (pn._compute, self.fast.compute):
                logs.append([])

                def retire(stage):
                    logs[-1].append(stage)
                    if stage == where:
                        raise Retired(stage)

                with self.assertRaisesRegex(Retired, where):
                    fn("rim", chart, planes, self.lib, True, retire)
            exact(self, *logs)
        bad = planes[0], np.zeros_like(planes[1]), *planes[2:]
        for native_math in (True, False):
            for fn in (pn._compute, self.fast.compute):
                with self.assertRaisesRegex(ValueError, "no_strong_pixels"):
                    fn("rim", chart, bad, self.lib, native_math, uninterrupted)

    def test_tilted_stereo(self):
        base, _, planes = scene()
        n = np.array([.017, -.999, -.031])
        chart = native.Chart((n/np.linalg.norm(n), 190.), dict(base.cam, d_cx=.125))
        outputs = []
        for fn in (pn._compute, self.fast.compute):
            log = []
            outputs.append((fn("rim", chart, planes, self.lib, True, log.append), log))
        exact(self, *outputs)
        self.assertIn("rim_angle", outputs[0][1])

    def test_rows_and_reasons(self):
        # Compare every ordered input to geometry, including failed boxes.
        def observe(name, fn):
            if name != "geometry":
                return fn

            def wrapped(*args):
                records.append(args[-1])
                try:
                    answer = fn(*args)
                except measure.NUMERIC as exc:
                    records.append((type(exc).__name__, str(exc)))
                    raise
                records.append(answer)
                return answer
            return wrapped

        slow_fit = probe._bind(track_seed.fit_rows, bootstrap=NS(
            evaluate=observe("geometry", track_seed.bootstrap.evaluate)))
        original = probe._bind(pn._compute, track_seed=NS(fit_rows=slow_fit))
        for stripes in (False, True):
            chart, _, planes = scene(stripes)
            pairs = []
            for fn in (original, self.fast._build(observe)):
                records, log = [], []
                args = "rim", chart, planes, self.lib, True
                self.assertTrue(self.fast.accepts(*args))
                hits = fn(*args, log.append)
                self.assertEqual(bool(hits), not stripes)
                self.assertIn("side_fit", log)
                pairs.append((hits, records, log))
            exact(self, *pairs)

    def test_same_window(self):
        for stripes in (False, True):
            chart, _, planes = scene(stripes)
            args = chart, planes, self.lib, True
            self.assertTrue(self.fast.accepts("rim", *args))
            stats = []
            for flag in (False, True):
                log = []
                result, details = self.fast.measure(*args, log.append, accelerated=flag, cycles=TIMING)
                stats.append(details)
                if flag:
                    exact(self, ref, (result, log))
                    self.assertGreater(details["work"]["scans"], 0)
                else:
                    ref = result, log
            exact(self, stats[0]["calls"], stats[1]["calls"])
            if not TIMING:
                continue
            methods = (pn._compute, self.fast.batch.compute, self.fast.compute)
            times = [[], [], []]
            for order in ((0, 1, 2), (1, 2, 0), (2, 0, 1)):
                check()
                for idx in order:
                    log = []
                    start = perf_counter_ns()
                    result = methods[idx]("rim", *args, log.append)
                    elapsed = perf_counter_ns()-start
                    exact(self, ref, (result, log))
                    times[idx].append(elapsed/1.e6)
            print("stripes" if stripes else "plain", "legacy/batch/combined ms",
                  [round(median(values), 2) for values in times], "calls", stats[0]["calls"])
            for unit in ("ms", "mcycles"):
                print(unit, stats[0][unit], "->", stats[1][unit])


if __name__ == "__main__":
    cv2.setNumThreads(1)
    if "--timing" in sys.argv:
        sys.argv.remove("--timing")
        TIMING = True
    run = unittest.main(exit=False)
    print("numpy", np.__version__, "opencv", cv2.__version__, check())
    sys.exit(not run.result.wasSuccessful())
