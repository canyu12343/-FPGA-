"""Generated VGA input only. No camera, storage capture or worker processes."""
from contextlib import ExitStack, redirect_stderr, redirect_stdout
import io
import os
from pathlib import Path
from statistics import median
import sys
import tempfile
from time import perf_counter_ns
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch
import zlib

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent), str(HERE.parents[2]/"software/host_pc")]
from rim_accelerate import budget

if __name__ == "__main__":
    budget.reserve()

from rim_batch.test_batch import scene, exact
import numpy as np
import cv2
from geometry_v11 import field_corner
from geometry_v11.joint import facets, uprights
from geometry_v11.optics import native
from geometry_v11.v19 import cold_groups, cold_seed, cold_sides
from geometry_v11.v19.work_cut import Retired, uninterrupted
from geometry_v11.v20.reentry import cold_math, rim_seed, fast_rim, rim_native
from geometry_v11.v20.reentry import parallel_nomination as pn
from geometry_v11.v20.reentry.rim_native import angles, binding, scans

INSTALLED = TIMING = False


def memory():
    if __name__ == "__main__":
        return budget.check()


class Rim(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import _ctypes
        stack = ExitStack()
        cls.addClassCleanup(stack.close)
        if not INSTALLED:
            # Isolate the offline build from all registered DLLs. The actual
            # station uses the fixed binding.OUTPUT path exclusively.
            tmp = stack.enter_context(tempfile.TemporaryDirectory(dir=HERE))
            stack.enter_context(patch.object(binding, "OUTPUT", Path(tmp)))
            binding.build()
        cls.runner = rim_native.load()
        cls.kernels = cold_math.load()
        stack.callback(_ctypes.FreeLibrary, cls.runner.lib._handle)
        print("CHECKED", *cls.runner.identity)

    def setUp(self):
        memory()

    def test_missing_wrong_or_disabled(self):
        with patch.dict(os.environ, {"PG200_RIM_NATIVE": "0"}):
            self.assertIsNone(pn._requested_rim())
            del os.environ["PG200_RIM_NATIVE"]
            self.assertIsNone(pn._requested_rim())
            os.environ["PG200_RIM_NATIVE"] = "yes"
            with self.assertRaisesRegex(RuntimeError, "invalid_PG200"):
                pn._requested_rim()
            os.environ["PG200_RIM_NATIVE"] = "1"
            self.assertEqual(pn._requested_rim(), self.runner.identity)
            with tempfile.TemporaryDirectory(dir=HERE) as td, patch.object(binding, "OUTPUT", Path(td)):
                with self.assertRaisesRegex(RuntimeError, "build_missing"):
                    pn._requested_rim()
                path, stamp = binding.artifacts()
                path.write_bytes(b"not a library")
                stamp.write_text("0"*64, encoding="ascii")
                with self.assertRaisesRegex(RuntimeError, "digest"):
                    rim_native.load()
                with self.assertRaisesRegex(RuntimeError, "digest"):
                    binding.build()

    def test_startup_protocol(self):
        # Emulate the two acknowledgements without starting sibling processes.
        def context(ack):
            ctx = Mock()
            ctx.RawArray.side_effect = lambda _, n: bytearray(n)
            ctx.Process.return_value.is_alive.return_value = False
            a, b = Mock(), Mock()
            a.recv.return_value = ack
            b.recv.return_value = ("ready", "lid")
            ctx.Pipe.side_effect = [(a, Mock()), (b, Mock())]
            return ctx

        for enabled in (False, True):
            identity = self.runner.identity if enabled else None
            expected = ("ready", "rim", identity) if enabled else ("ready", "rim")
            out, err = io.StringIO(), io.StringIO()
            with patch.dict(os.environ, {"PG200_RIM_NATIVE": str(int(enabled))}), \
                    redirect_stderr(err), redirect_stdout(out):
                ctx = context(expected)
                with pn.Helpers(ctx, None) as channel:
                    self.assertEqual(channel.rim_identity, identity)
                    args = [c.kwargs["args"][-1] for c in ctx.Process.call_args_list]
                    self.assertEqual(args, [identity, None])
                if enabled:
                    with self.assertRaisesRegex(RuntimeError, "rim_native_start_failed"):
                        pn.Helpers(context(("ready", "rim")), None)
            self.assertEqual(out.getvalue(), "")
            signal = "PG200_RIM_NATIVE_READY "+" ".join(identity)+"\n" if enabled else ""
            self.assertEqual(err.getvalue(), signal)

    def test_trace_and_wipe(self):
        chart, _, planes = scene()
        ev = NS(observed=planes[:2], eyes=planes[2:])
        probes = NS(accumulate=lambda *args: None, hypotheses=lambda *args: ())
        for identity in (None, self.runner.identity):
            buf = bytearray(pn.SIZE)
            a, b = Mock(), Mock()
            a.recv.side_effect = lambda: ("rim", a.send.call_args.args[0][0], "ok", [], 30.)
            b.recv.side_effect = lambda: ("lid", b.send.call_args.args[0][0], "ok", {}, 17.)
            channel = pn.Channel((a, b), buf, rim_identity=identity)
            args = chart, chart, ev, (), probes, dict(extra=True, full_face=None), uninterrupted
            if identity:
                with self.assertRaisesRegex(RuntimeError, "provider_mismatch"):
                    channel.search(*args, {})
            trace = {"nomination_backend": "native"}
            channel.search(*args, trace)
            self.assertEqual(trace["parallel_rim_ms"], 30.)
            self.assertEqual(trace.get("parallel_rim_native_ms"), 30. if identity else None)
            self.assertEqual(trace.get("rim_native_sha256"), identity[1] if identity else None)
            self.assertFalse(any(buf))

    def test_single_worker(self):
        chart, _, planes = scene()
        buf = bytearray(pn.SIZE)
        for a, src in zip(pn._planes(buf), planes):
            np.copyto(a, src)
        tag = 1, zlib.crc32(buf), True
        stop = NS(is_set=lambda: False)
        original = pn._compute("rim", chart, planes, self.kernels, True, uninterrupted)
        for signature in (None, self.runner.identity, ("wrong", "0"*64)):
            pipe = Mock()
            pipe.recv.side_effect = [(tag, chart), None]
            # Same-process test only. The already validated DLL stays open once.
            with patch.object(rim_native, "load", return_value=self.runner) as loaded:
                pn._helper(pipe, "rim", buf, stop, signature)
            self.assertEqual(loaded.called, signature is not None)
            replies = [call.args[0] for call in pipe.send.call_args_list]
            if signature not in (None, self.runner.identity):
                self.assertEqual(replies, [("failed", "rim", "rim_native_start_mismatch")])
                continue
            self.assertEqual(replies[0], ("ready", "rim", signature) if signature else ("ready", "rim"))
            self.assertEqual(replies[1][:3], ("rim", tag, "ok"))
            exact(self, original, replies[1][3])
            self.assertEqual(zlib.crc32(buf), tag[1])

    def test_rows_and_views(self):
        base, cols, planes = scene(True)
        q, valid = planes[:2]
        for h, x in ((190., q), (190., np.full_like(q, 314)), (465., np.full_like(q, 5694))):
            chart = native.Chart((base.n, h), base.cam)
            old = cold_sides.accumulate(cold_seed.Nomination(chart), x, valid)
            new = scans.accumulate(cold_seed.Nomination(chart), x, valid)
            exact(self, vars(old), vars(new))
        rng = np.random.default_rng(42)
        noise = tuple(rng.integers(0, 256, q.shape, "u1") for _ in range(2))
        for images in (planes[2:], noise, (planes[2], 255-planes[3])):
            chart = cold_seed.Nomination(base)
            optical = scans.Scans(self.runner.lib, chart, images)
            for mode in cold_groups.modes(cols):
                args = chart, cols, mode
                exact(self, rim_seed.transitions(chart, images, cols, mode), optical.peaks(*args))
            for height in (160., 232.):
                box = chart.box(field_corner.Profile(-110., 0., 110., 38., np.pi/4.), height)
                exact(self, facets.outlines(chart, images, box), optical.outline(box))

    def test_fan_and_candidates(self):
        base, _, planes = scene()
        rng = np.random.default_rng(22)
        for n in (6, 15, 32, 71, 129, 257, 384):
            x = np.linspace(-85., 85., n)
            for angle in (.02, .66, 1.2, 1.51):
                profile = field_corner.Profile(-110., 0., 110., 38., np.float64(angle))
                d = profile.at(x, base.F)+rng.normal(0., .025, n)
                cols = uprights.Columns(x, d*base.h/base.B, d, np.full(n, 50., "f"), np.full(n, 232.))
                mode = uprights.Mode(38., 232., np.arange(n), (-85., 85.), 1.)
                args = base, cols, mode, profile
                exact(self, list(rim_seed.orientations(*args)), list(angles.orientations(*args)))
        for stripes in (False, True):
            base, _, planes = scene(stripes)
            chart = cold_seed.Nomination(base)
            self.assertTrue(cold_math.attach(chart, self.kernels))
            cols = cold_sides.accumulate(chart, *planes[:2])
            old, new = [], []
            rows = list(fast_rim.candidates(chart, planes[2:], cols, checkpoint=old.append))
            optical = scans.Scans(self.runner.lib, chart, planes[2:])
            search = angles.Search(chart, optical, self.kernels.strip_boundary)
            actual = list(rim_native._candidates(chart, cols, search, new.append))
            self.assertTrue(rows)
            exact(self, (rows, old), (actual, new))

    def test_withdraw_and_reject(self):
        chart, _, planes = scene()
        for where in ("start", "rim_mode", "rim_angle", "side_fit"):
            logs = []
            for worker in (None, self.runner):
                logs.append([])

                def retire(stage):
                    logs[-1].append(stage)
                    if stage == where:
                        raise Retired(stage)

                with self.assertRaisesRegex(Retired, where):
                    pn._compute("rim", chart, planes, self.kernels, True, retire, rim=worker)
            exact(self, *logs)
        for kind, use in (("lid", True), ("rim", False)):
            with self.assertRaisesRegex(RuntimeError, "wrong_scope"):
                pn._compute(kind, chart, planes, self.kernels, use, uninterrupted, rim=self.runner)
        bad = planes[0], np.zeros_like(planes[1]), *planes[2:]
        for worker in (None, self.runner):
            with self.assertRaisesRegex(ValueError, "no_strong_pixels"):
                pn._compute("rim", chart, bad, self.kernels, True, uninterrupted, rim=worker)

    def test_same_windows(self):
        for scene_name in ("plain", "stripes", "tilt"):
            chart, _, planes = scene(scene_name == "stripes")
            if scene_name == "tilt":
                n = np.array([.017, -.999, -.031])
                chart = native.Chart((n/np.linalg.norm(n), 190.), dict(chart.cam, d_cx=.125))
            args = "rim", chart, planes, self.kernels, True
            times = [[], []]
            for i in range(3 if TIMING and scene_name != "tilt" else 1):
                memory()
                values = {}
                for k in (i % 2, 1-i % 2):
                    checks = []
                    t = perf_counter_ns()
                    hits = pn._compute(*args, checks.append, rim=self.runner if k else None)
                    times[k].append((perf_counter_ns()-t)/1.e6)
                    values[k] = hits, checks
                exact(self, values[0], values[1])
                self.assertIn("rim_angle", values[0][1])
                if scene_name != "tilt":
                    self.assertEqual(bool(hits), scene_name == "plain")
            if len(times[0]) > 1:
                print(scene_name, "old/native ms", [round(median(s), 3) for s in times])


if __name__ == "__main__":
    cv2.setNumThreads(1)
    if "--installed" in sys.argv:
        sys.argv.remove("--installed")
        INSTALLED = True
    if "--timing" in sys.argv:
        sys.argv.remove("--timing")
        TIMING = True
    run = unittest.main(exit=False)
    print("numpy", np.__version__, "opencv", cv2.__version__, memory())
    sys.exit(not run.result.wasSuccessful())
