"""Generated VGA only. No file inputs, live imports, or configured build loads."""
from contextlib import ExitStack
import ctypes as ct
from pathlib import Path
import site
from statistics import median
import sys
from types import MethodType, SimpleNamespace
import unittest

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent/"real_rim"), str(HERE.parents[2]/"software/host_pc")]
if __name__ == "__main__":
    import memory_guard as mem
    mem.LIMIT = 190*mem.MiB
    mem.restrict()
    k = mem.kernel
    info = mem._Job(flags=0x300, process_limit=mem.LIMIT, job_limit=mem.LIMIT)
    mask, system = ct.c_size_t(), ct.c_size_t()
    if (not k.SetInformationJobObject(mem.job, 9, ct.byref(info), ct.sizeof(info))
            or not k.GetProcessAffinityMask(mem.this, ct.byref(mask), ct.byref(system))
            or not k.SetProcessAffinityMask(mem.this, ct.c_size_t(1 << (mask.value.bit_length()-1)))
            or not k.SetPriorityClass(mem.this, 0x40)):
        raise ct.WinError()


def budget():
    if __name__ == "__main__":
        data = (ct.c_ulonglong*13)()
        if not k.K32GetPerformanceInfo(data, ct.sizeof(data)):
            raise ct.WinError()
        if data[5]*data[10] < 2.6*1024**3:
            raise SystemExit("postpone_low_ram")
        mem.peak()


budget()
if sys.flags.no_user_site and site.getusersitepackages() not in sys.path:
    sys.path.append(site.getusersitepackages())
import cv2
import numpy as np
from geometry_v11 import field_corner, field_edges
from geometry_v11.joint import uprights
from geometry_v11.optics import native
from geometry_v11.panels import Rejected
from geometry_v11.v19 import cold_kernel, cold_groups, cold_seed
from geometry_v11.v19.work_cut import Retired, uninterrupted
from geometry_v11.v20.reentry import cold_math, fast_rim, parallel_nomination, rim_seed
from geometry_v11.v20.reentry.cold_math import adapters
import batch

TIMING = False


def exact(test, first, other):
    test.assertIs(type(first), type(other))
    if isinstance(first, (list, tuple)):
        test.assertEqual(len(first), len(other))
        for a, b in zip(first, other):
            exact(test, a, b)
    elif isinstance(first, dict):
        test.assertEqual(list(first), list(other))
        for key in first:
            exact(test, first[key], other[key])
    elif isinstance(first, (uprights.Mode, field_corner.Profile)):
        exact(test, vars(first), vars(other))
    elif isinstance(first, (np.ndarray, np.generic, float)):
        a, b = np.asarray(first), np.asarray(other)
        test.assertEqual((a.shape, a.dtype), (b.shape, b.dtype))
        test.assertTrue(a.tobytes() == b.tobytes(), f"changed numeric result {a.shape}")
    else:
        test.assertEqual(first, other)


def scene(stripes=False):
    cam = dict(fx=520., fy=515., cx=320., cy=240., d_cx=0., baseline_mm=58., width=640, height=480)
    chart = native.Chart(([0., -1., 0.], 190.), cam)
    profile = field_corner.Profile(-110., 0., 110., 38., np.pi/4.)
    x = np.arange(-106.5, 107., 3.)
    d = profile.at(x, chart.F)
    columns = uprights.Columns(x, d*chart.h/chart.B, d, np.full(x.shape, 80., "f"), np.full(x.shape, 232.))
    box = chart.box(profile, 232.)
    eyes = []
    for eye, view in enumerate(("left", "right")):
        img = np.full((480, 640), 10, "u1")
        points = np.rint(box[view]).astype("i")
        cv2.fillConvexPoly(img, points[[0, 1, 3, 2]], 98)
        cv2.fillConvexPoly(img, points[[0, 1, 5, 4]], 203)
        if stripes:
            for edge in (-94., -78., -60., -42., -19., 18., 43., 60., 78., 94.):
                a = profile.at(np.array([edge]), chart.F)[0]
                u = round(edge+320.-eye*a)
                img[220:355, u:u+7] = 32
        eyes.append(img)
    code = np.rint(profile.at(np.arange(640)-320., chart.F)*64.).astype("u2")
    planes = (np.tile(code, (480, 1)), eyes[0] != 10, *eyes)
    for plane in planes:
        plane.flags.writeable = False
    return chart, columns, planes


class RimBatch(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        budget()
        stack = ExitStack()
        cls.addClassCleanup(stack.close)
        cls.probe = stack.enter_context(batch.trial())
        lib = cls.probe.lib
        pair = [ct.c_void_p, ct.c_size_t]
        lib.stereo_columns.argtypes = pair*6 + [ct.c_double] + pair
        lib.stereo_stack.argtypes = pair*5
        lib.stereo_columns.restype = lib.stereo_stack.restype = ct.c_int
        adapters._check_reduction()

    def charts(self, base):
        a, b = cold_seed.Nomination(base), cold_seed.Nomination(base)
        lib = self.probe.lib
        # Use the existing stereo_columns and stack from this private build.
        a.cold_columns = MethodType(batch._bind(cold_kernel.columns, library=lambda: lib), a)
        for chart in (a, b):
            chart.cold_stack = batch._bind(cold_kernel.stack, library=lambda: lib)
            self.assertTrue(cold_math.attach(chart, lib))
        return a, b

    def setUp(self):
        budget()
        self.probe.counts.clear()

    def test_profile_fan(self):
        chart, cols, _ = scene()
        peaks = [(float(x), .8) for x in np.linspace(-110., 110., 12)]
        for n in (6, 7, 8, 51, 128, 129, 257, 384):
            rng = np.random.default_rng(n)
            x = rng.choice(np.arange(-35., 36.), n)
            d = rng.uniform(15., 22., n)
            mid = np.array([0., -0., 0., 0., 0., 39., 0.])
            args = (chart, x, d, rng.random(n), mid-11., mid, mid+11.)
            exact(self, cold_groups._fit_groups(*args), self.probe.fit(*args))
        self.assertGreater(self.probe.counts["equivalent_masks"], 0)
        self.assertEqual(self.probe.counts["profile_fallback"], 0)
        for c in (cols, uprights.Columns(*(np.repeat(a, 2) for a in vars(cols).values()))):
            mode = cold_groups.modes(c)[0]
            for z in (peaks[:4], peaks[:5], peaks, [(x, .19) for x, _ in peaks]):
                args = chart, c, mode, z
                exact(self, cold_groups.triples(*args), self.probe.triples(*args))
        self.assertEqual(self.probe.counts["profile_batches"], 12)
        bad = chart, x, 1000.+d, np.ones(n), mid-11., mid, mid+11.
        exact(self, cold_groups._fit_groups(*bad), self.probe.fit(*bad))
        self.assertEqual(self.probe.counts["profile_fallback"], 1)

    def test_transition_vector(self):
        base, cols, planes = scene(True)
        rng = np.random.default_rng(32)
        mode = cold_groups.modes(cols)[0]
        noise = tuple(rng.integers(0, 256, (480, 640), "u1") for _ in range(2))
        captured = []

        def tap(scores, *args):
            captured.append(scores.copy())
            return field_edges.peak_list(scores, *args)

        standard = batch._bind(rim_seed.transitions, field_edges=SimpleNamespace(peak_list=tap))
        for normal, cx, d_cx in (([0., -1., 0.], 320., 0.), ([.03, -.98, -.19], 37., 2.75)):
            normal = np.array(normal)/np.linalg.norm(normal)
            chart = native.Chart((normal, 190.), dict(base.cam, cx=cx, d_cx=d_cx))
            for eyes in (planes[2:], noise, (planes[2], 255-planes[3]), (noise[0], np.zeros_like(noise[1]))):
                old, new = self.charts(chart)
                a = standard(old, eyes, cols, mode)
                expected = captured[-1]
                exact(self, expected, self.probe._scores(new, eyes, cols, mode)[1])
                exact(self, a, self.probe.transitions(new, eyes, cols, mode))
        self.assertEqual(self.probe.counts["scan_fallback"], 0)
        old, new = self.charts(base)
        for chart in (old, new):
            for scan in chart.scan:
                scan[8] = -1.
        for chart, f in ((old, standard), (new, self.probe.transitions)):
            with self.assertRaisesRegex(Rejected, "chart_behind_camera"):
                f(chart, planes[2:], cols, mode)

    def test_candidates_and_cut(self):
        for stripes in (False, True):
            base, cols, planes = scene(stripes)
            for ok in (True, False):
                old, new = self.charts(base)
                eyes = planes[2:] if ok else (planes[2], np.zeros_like(planes[3]))
                log_a, log_b = [], []
                a = list(fast_rim.candidates(old, eyes, cols, checkpoint=log_a.append))
                b = list(self.probe.candidates(new, eyes, cols, checkpoint=log_b.append))
                exact(self, (a, log_a), (b, log_b))
                self.assertEqual(bool(a), ok)
        self.assertGreater(self.probe.counts["profile_batches"], 0)
        self.assertEqual(self.probe.counts["scan_fallback"], 0)
        for cut in ("rim_mode", "rim_angle", "side_fit"):
            logs = []
            for compute, chart in zip((parallel_nomination._compute, self.probe.compute), self.charts(base)):
                logs.append([])

                def retire(stage):
                    logs[-1].append(stage)
                    if stage == cut:
                        raise Retired(stage)

                with self.assertRaisesRegex(Retired, cut):
                    compute("rim", chart, planes, self.probe.lib, True, retire)
            exact(self, *logs)

    def test_nomination(self):
        for stripes in (False, True):
            base, _, planes = scene(stripes)
            logs, results = [], []
            for compute, chart in zip((parallel_nomination._compute, self.probe.compute), self.charts(base)):
                logs.append([])
                results.append(compute("rim", chart, planes, self.probe.lib, True, logs[-1].append))
            exact(self, *logs)
            exact(self, *results)
            self.assertIn("side_fit", logs[0])
            # The plain faces recover a solid. Repeated printed stripes feed
            # false triples into the same downstream geometry rejection.
            self.assertEqual(bool(results[0]), not stripes)
            pairs = []
            for turn in range(4 if TIMING else 1):
                budget()
                charts = self.charts(base)
                pair = {}
                for idx in (turn & 1, 1-(turn & 1)):
                    hits, stats = self.probe.measure(charts[idx], planes, self.probe.lib, True, uninterrupted,
                                                      accelerated=bool(idx), cycles=TIMING)
                    exact(self, results[0], hits)
                    pair[idx] = stats
                self.assertGreater(pair[1]["work"]["scans"], 0)
                if stripes:
                    self.assertGreater(pair[1]["work"]["profile_batches"], 0)
                self.assertEqual(pair[0]["calls"], pair[1]["calls"])
                pairs.append(pair)
            if TIMING:
                print("printed" if stripes else "plain", pair[1]["calls"], pair[1]["work"])
                for unit in ("ms", "mcycles"):
                    for idx in (0, 1):
                        print(("legacy", "batch")[idx], unit,
                              {k: round(median(p[idx][unit][k] for p in pairs), 3)
                               for k in pair[idx][unit]})
                    print("paired_saved", unit,
                          round(median(p[0][unit]["total"]-p[1][unit]["total"] for p in pairs), 3))


if __name__ == "__main__":
    cv2.setNumThreads(1)
    if "--timing" in sys.argv:
        sys.argv.remove("--timing")
        TIMING = True
    result = unittest.main(exit=False)
    if not k.QueryInformationJobObject(mem.job, 9, ct.byref(info), ct.sizeof(info), None):
        raise ct.WinError()
    print("numpy", np.__version__, mem.peak(), "job_commit_mib", round(info.peak_job/mem.MiB, 2))
    sys.exit(not result.result.wasSuccessful())
