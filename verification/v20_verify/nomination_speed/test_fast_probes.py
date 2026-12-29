"""Single-core, generated-only paired-edge checks for the cold nominations."""
from contextlib import ExitStack, nullcontext
import ctypes as ct
from pathlib import Path
import site
from statistics import median
import sys
from time import perf_counter_ns
from types import SimpleNamespace
import unittest
from unittest.mock import patch

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent/"reentry"), str(HERE.parent/"scale_axis"),
                str(HERE.parents[2]/"software/host_pc")]
if __name__ == "__main__":
    sys.path.insert(0, str(HERE.parent/"real_rim"))
    import memory_guard as mem
    mem.LIMIT = 190*mem.MiB
    mem.restrict()
    kernel = mem.kernel
    info = mem._Job(flags=0x300, process_limit=mem.LIMIT, job_limit=mem.LIMIT)
    mask, system = ct.c_size_t(), ct.c_size_t()
    if (not kernel.SetInformationJobObject(mem.job, 9, ct.byref(info), ct.sizeof(info))
            or not kernel.GetProcessAffinityMask(mem.this, ct.byref(mask), ct.byref(system))
            or not kernel.SetProcessAffinityMask(mem.this, ct.c_size_t(mask.value & -mask.value))
            or not kernel.SetPriorityClass(mem.this, 0x40)):
        raise ct.WinError()
if sys.flags.no_user_site and site.getusersitepackages() not in sys.path:
    sys.path.append(site.getusersitepackages())

import cv2
import numpy as np
from geometry_v11.joint import facets, lines
from geometry_v11.panels import Rejected
from geometry_v11.v19 import track_seed
from geometry_v11.v20.reentry import fast_rim
import test_fast_rim as rim
import test_paired_scale as stereo
import fast_probes

TIMING = False


def result(f, *args):
    try:
        value = f(*args)
    except Rejected as error:
        return ("rejected", str(error))
    return ("ok", vars(value) if isinstance(value, lines.Lines) else value)


class Nomination(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        stack = ExitStack()
        cls.addClassCleanup(stack.close)
        cls.probes = stack.enter_context(fast_probes.trial())

    def same(self, chart, eyes, box):
        args = (chart, eyes, box)
        rim.compare(self, result(facets.outlines, *args), result(self.probes.outlines, *args))
        args = (eyes, np.asarray(box["corners"]), chart.cam)
        a = result(lines.extract, *args)
        rim.compare(self, a, result(self.probes.extract, *args))
        return a[0]

    def test_both_eyes_and_tilts(self):
        for tilt in (0., .11, -.13):
            _, _, state, _ = stereo._scene(tilt=tilt)
            eyes, chart = state.evidence.eyes, state.chart
            box = state.proposal
            self.assertEqual(self.same(chart, eyes, box), "ok")
            self.assertEqual(self.same(chart, (eyes[0], 255-eyes[1]), box), "rejected")
            self.assertEqual(self.same(chart, (eyes[0], np.zeros_like(eyes[1])), box), "rejected")
            self.same(chart, eyes, dict(corners=np.asarray(box["corners"])+[0., 180., 0.]))
            self.same(chart, eyes, dict(corners=np.asarray(box["corners"])+[0., 0., 15000.]))

    def test_boundary_and_parallel(self):
        rng = np.random.default_rng(930)
        eyes = rng.integers(0, 256, (2, 64, 82), dtype="u1")
        n = 3
        centers = np.zeros((2, n, 35, 2))
        centers[..., 0] = np.linspace(7., 67., 35)
        centers[..., 1] = 7.
        centers[0, 0, :3, 1] = [np.nextafter(7., 0.), 7., np.nextafter(7., 8.)]
        centers[1, 0, :, 1] = 15.
        centers[:, 1, :, 1] = 20.
        centers[:, 2, :, 1] = 23.25
        centers[0, 2, 0, 1] = np.nextafter(23.25, 20.)
        data = np.tile([0., 1., 60., 0., 7., 20., 60.], (2, n, 1))
        same = np.zeros((n, n), bool)
        same[2, 1] = True
        raw, valid = self.probes._scan(eyes, centers, data, same)
        coords = centers[..., None, :]+data[:, :, None, None, :2]*fast_probes.STROKES[:, None]
        expected = np.all((coords > 1.) & (coords < [80., 62.]), axis=(0, 3, 4))
        expected[2, 0] = False
        np.testing.assert_array_equal(valid, expected)
        self.assertEqual(valid[0, :3].tolist(), [False, False, True])
        self.assertEqual(valid[2, :2].tolist(), [False, True])
        for i in (0, 1):
            np.testing.assert_array_equal(raw[i], lines.sample(eyes[i], coords[i]))

    def test_random_vga_and_saturation(self):
        rng = np.random.default_rng(169)
        chart, _, _, row, _ = rim.fixture()
        chart.cam.update(cx=320., cy=240., fx=495.2, fy=492., d_cx=.315)
        eyes = rng.integers(0, 256, (2, 480, 640), dtype="u1")
        for _ in range(15):
            corners = np.asarray(row[2]["corners"]) + rng.uniform(-1., 1., (8, 3))
            for stroke in (True, False):
                edges = (np.asarray(lines.visible(corners, chart.cam), int)[:, :2] if stroke
                         else fast_probes.RIM_EDGES[7])
                a, b = corners[edges[:, 0], None], corners[edges[:, 1], None]
                t = fast_probes.STROKE_POSITION[:, None] if stroke else fast_probes.RIM_POSITION
                world = a*(1.-t)+b*t if stroke else a+(b-a)*t
                expected = lines.projection(world, chart.cam)
                actual = self.probes._centers(corners, edges, chart.cam, stroke)
                self.assertTrue(expected.tobytes() == actual.tobytes())
            self.same(chart, eyes, dict(corners=corners))
        checker = np.where((np.arange(640) % 5) > 1, 255, 0).astype("u1")
        eyes[:] = checker
        self.same(chart, eyes, row[2])

    def test_candidates_fit_and_witness(self):
        chart, eyes, columns, row, q = rim.fixture()
        ev = SimpleNamespace(eyes=eyes, observed=(q, np.ones_like(q, bool)))
        views = [dict(disp_q=q, conf=np.full(q.shape, 194, "u1")) for _ in range(8)]
        probes = SimpleNamespace(accumulate=lambda *args: columns, hypotheses=lambda *args: [row])

        def solve():
            stages = []
            rows = list(fast_rim.candidates(chart, eyes, columns, checkpoint=stages.append))
            self.assertTrue(rows)
            box, proof = track_seed.pairs(chart, ev, views, probes=probes, checkpoint=stages.append,
                                          extra=lambda *args: iter(rows))
            self.assertEqual(set(proof["observations"]), {"left", "right"})
            return rows, box, proof, stages

        ordinary = solve()
        with self.probes.enabled():
            candidate = solve()
        rim.compare(self, ordinary, candidate)
        self.assertIs(lines.extract, fast_probes.ORIGINAL_LINES)
        self.assertIs(facets.outlines, fast_probes.ORIGINAL_OUTLINE)

    def test_timing(self):
        if not TIMING:
            self.skipTest("pass --timing for a short comparison")
        chart, eyes, columns, row, q = rim.fixture()
        box = row[2]
        for name, pair, args in [
            ("outline", (facets.outlines, self.probes.outlines), (chart, eyes, box)),
            ("extract", (lines.extract, self.probes.extract), (eyes, np.asarray(box["corners"]), chart.cam))
        ]:
            samples = [[], []]
            for trial in range(8):
                for k in (trial%2, 1-trial%2):
                    start = perf_counter_ns()
                    for _ in range(6):
                        pair[k](*args)
                    if trial:
                        samples[k].append((perf_counter_ns()-start)*1.e-6/6)
            print(name, "ms per call, original / candidate", *[round(median(s), 4) for s in samples])

        # Same measured-column fixture, all seven orientations and the complete
        # fit of every emitted candidate. Count probes separately from timing.
        valid = np.ones_like(q, bool)

        def branch():
            rows = fast_rim.candidates(chart, eyes, columns)
            return track_seed.fit_rows(chart, q, valid, eyes, columns, rows, lambda _: None)

        with patch.object(facets, "outlines", wraps=facets.outlines) as draw, \
                patch.object(lines, "extract", wraps=lines.extract) as locate:
            reference = branch()
        calls = (draw.call_count, locate.call_count)
        self.assertTrue(reference)
        self.assertGreater(min(calls), 0)
        samples = [[], []]
        for trial in range(6):
            for k in (trial%2, 1-trial%2):
                with self.probes.enabled() if k else nullcontext():
                    start = perf_counter_ns()
                    result = branch()
                    if trial:
                        samples[k].append((perf_counter_ns()-start)*1.e-6)
                rim.compare(self, reference, result)
        print("portable rim and fit", calls, "ms", *[round(median(s), 4) for s in samples])


if __name__ == "__main__":
    cv2.setNumThreads(1)
    if "--timing" in sys.argv:
        TIMING = True
        sys.argv.remove("--timing")
    try:
        unittest.main()
    finally:
        if not kernel.QueryInformationJobObject(mem.job, 9, ct.byref(info), ct.sizeof(info), None):
            raise ct.WinError()
        print("NumPy", np.__version__, "job peak MiB", round(info.peak_job/mem.MiB, 2))
