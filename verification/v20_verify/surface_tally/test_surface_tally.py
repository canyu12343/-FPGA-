"""Synthetic-only terminal audits, with a temporary private native kernel."""
import ctypes as ct
import json
import os
from pathlib import Path
import site
import subprocess
import sys
import tempfile
from types import SimpleNamespace as Obj
import unittest
import weakref

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent), str(HERE.parent/"reentry"), str(HERE.parent/"real_rim"),
                str(HERE.parents[2]/"software/host_pc")]
if __name__ == "__main__":
    import memory_guard as mem
    mem.LIMIT = 190*mem.MiB
    mem.restrict()
    info = mem._Job(flags=0x300, process_limit=mem.LIMIT, job_limit=mem.LIMIT)
    mask, system = ct.c_size_t(), ct.c_size_t()
    if (not mem.kernel.SetInformationJobObject(mem.job, 9, ct.byref(info), ct.sizeof(info))
            or not mem.kernel.GetProcessAffinityMask(mem.this, ct.byref(mask), ct.byref(system))
            or not mem.kernel.SetProcessAffinityMask(mem.this, ct.c_size_t(mask.value & -mask.value))):
        raise ct.WinError()
if sys.flags.no_user_site and site.getusersitepackages() not in sys.path:
    sys.path.append(site.getusersitepackages())

import cv2
import numpy as np
from geometry_v11.joint import current
from geometry_v11.panels import Rejected
from geometry_v11.v19 import acquire, fast_track, probe_backend
from test_fast_rim import fixture
from surface_tally import observe


def setup(kernel=None):
    chart, eyes, _, row, q = fixture()
    box = dict(row[2], method="facets")
    ev = Obj(eyes=eyes, observed=(q, np.ones_like(q, bool)))
    engine = current.Refit(chart, eyes, *ev.observed, box)
    initial = acquire.Initial(chart, ev, box, engine, {"refinement": "refine", "source": "measured_floor"})
    model = acquire.Confirm(initial, None, None)
    model.lock.warp.propose = lambda _: (0, 0)
    if kernel is not None:
        probe_backend.install(engine, kernel, {"fast_patches": 0, "portable_patches": 0})
    return model, (*eyes, q, np.full_like(q, 0xc2, "u1"))


def drop(model, data):
    p = model.lock.engine.patch
    i = p.regions[-1][0]
    data[-1][p.y[i], p.x[i]] = 0xd2


class Surface(unittest.TestCase):
    def test_terminal_counts_and_filter(self):
        model, data = setup()
        before = model.challenge(data, {})
        other, second = setup()
        with observe(model) as report:
            self.assertEqual(before, model.challenge(data, {}))
            drop(model, data)
            with self.assertRaisesRegex(Rejected, "^lost_second_surface$"):
                model.challenge(data, {})
            other.challenge(second, {})
        self.assertEqual(report.totals["challenges"], 2)
        self.assertEqual(report.totals["ok"], 1)
        self.assertEqual(report.totals["lost.zero_shift"], 1)
        self.assertEqual(report.totals["portable_audits"], 1)
        self.assertEqual(report.totals["portable_disagreement"], 0)
        self.assertEqual(report.faces["1.initial.axis2"]["fail.x0"], 1)
        self.assertEqual(report.faces["1.initial.axis1"]["pass"], 1)
        self.assertEqual(report.totals["diagnostic_errors"], 0)
        self.assertIn("native_millipx_sum", report.anchors["1"])
        json.dumps(report.report(), allow_nan=False)

    def test_drift_and_multiple_anchors(self):
        with observe() as report:
            for delta in (15, 16):
                owner, data = setup()
                p = owner.lock.engine.patch
                i = p.by_face[-1]
                data[2][p.y[i], p.x[i]] += delta
                if delta == 16:
                    with self.assertRaisesRegex(Rejected, "lost_second_surface"):
                        owner.challenge(data, {})
                else:
                    owner.challenge(data, {})
        self.assertEqual(len(report.anchors), 2)
        self.assertEqual(report.faces["2.initial.axis2"]["fail.drift"], 1)
        self.assertEqual(report.faces["2.initial.axis2"]["drift_millipx_max"], 250)
        self.assertEqual(report.totals["diagnostic_errors"], 0)

    def test_dispatch_fallback_and_aggregate(self):
        with observe() as report:
            for _ in range(2):
                owner, data = setup(Obj(surface=lambda *args: None))
                p = owner.lock.engine.patch
                i = p.by_face[-1]
                data[2][p.y[i], p.x[i]] += 64
                with self.assertRaisesRegex(Rejected, "lost_second_surface"):
                    owner.challenge(data, {})
        out = report.report(detail=True)
        self.assertEqual(out["totals"]["portable_audits"], 2)
        self.assertEqual(out["totals"]["native_audits"], 0)
        self.assertEqual(out["totals"]["portable_disagreement"], 0)
        weak = out["faces"]["initial.axis2"]
        self.assertEqual(weak["fail.inlier52"], 2)
        self.assertEqual(weak["fail.fraction19"], 2)
        self.assertEqual(weak["first.minimum8"], 2)
        self.assertNotIn("geometry_checks", weak)
        self.assertEqual(weak["margin_min"], out["anchor_faces"]["1.initial.axis2"]["margin_min"])
        self.assertEqual(weak["sites"], 2*out["anchors"]["1"]["axis2_sites"])

    def test_translated_addresses_and_successful_retry(self):
        model, data = setup()
        model.lock.warp.propose = lambda _: (1, 0)
        # Force the registration branch, preserving the real translated fit.
        def fail(*args):
            raise Rejected("lost_second_surface")
        model.lock.calibration.update = fail
        shifted = tuple(np.roll(a, 1, axis=1) for a in data)
        with observe() as report:
            out = model.challenge(shifted, {})
            self.assertEqual(out["evidence"]["registration_px"], [1, 0])
            drop(model, data)
            with self.assertRaisesRegex(Rejected, "lost_second_surface"):
                model.challenge(tuple(np.roll(a, 1, axis=1) for a in data), {})
        self.assertEqual(report.totals["registered_ok"], 1)
        self.assertEqual(report.totals["lost_second_surface"], 1)
        self.assertEqual(report.totals["lost.translated"], 1)
        self.assertEqual(report.faces["1.translated.axis2"]["fail.x0"], 1)
        self.assertEqual(report.totals["portable_disagreement"], 0)
        self.assertEqual(report.totals["diagnostic_errors"], 0)

    def test_identity_privacy_and_cleanup(self):
        error = ValueError("sensitive-details-never-export")
        owner = acquire.Confirm.__new__(acquire.Confirm)
        owner.guard, owner.provenance = None, {}
        box = dict(evidence=dict(registration_px=[0, 0]))
        owner.lock = Obj(update=lambda *args: box)
        tools = tuple(sys.monitoring.get_tool(i) for i in (3, 4))
        def fail(*args):
            raise error
        with self.assertRaises(ValueError) as thrown:
            with observe() as report:
                self.assertIs(owner.challenge([0]*4, {}), box)
                owner.lock.update = fail
                owner.challenge([0]*4, {})
        self.assertIs(thrown.exception, error)
        self.assertNotIn("sensitive", json.dumps(report.report()))
        self.assertEqual(report.totals["other"], 1)
        self.assertEqual(tools, tuple(sys.monitoring.get_tool(i) for i in (3, 4)))
        ref = weakref.ref(owner)
        del owner
        self.assertIsNone(ref())

    @unittest.skipUnless(os.name == "nt" and fast_track.TOOLCHAIN.is_file(), "Win64 MinGW")
    def test_real_native_and_disagreement(self):
        from _ctypes import FreeLibrary
        with tempfile.TemporaryDirectory(dir=HERE, prefix="kernel_") as folder:
            dll = Path(folder)/"surface.dll"
            subprocess.run([fast_track.TOOLCHAIN, *fast_track.FLAGS, fast_track.SOURCE, "-o", dll],
                           cwd=folder, timeout=30, check=True, creationflags=subprocess.CREATE_NO_WINDOW,
                           env=dict(os.environ, TEMP=folder, TMP=folder, TMPDIR=folder))
            lib = ct.CDLL(str(dll))
            try:
                real = lib.pg_surface
                real.argtypes = [ct.c_void_p, ct.c_size_t]*8
                real.restype = ct.c_int

                def changed(*args):
                    status = real(*args)
                    ct.cast(args[-2], ct.POINTER(ct.c_int32))[0] = 0
                    return status

                class Native:
                    surface = fast_track.Kernels.surface

                for kernel in (real, changed):
                    provider = Native()
                    provider.lib = Obj(pg_surface=kernel)
                    owner, data = setup(provider)
                    drop(owner, data)
                    with observe() as report:
                        with self.assertRaisesRegex(Rejected, "lost_second_surface"):
                            owner.challenge(data, {})
                    self.assertEqual(report.totals["native_audits"], 1)
                    self.assertEqual(report.totals["native_disagreement"], int(kernel is changed))
                    self.assertEqual(report.totals["diagnostic_errors"], 0)
                    self.assertEqual(report.faces["1.initial.axis2"]["fail.x0"], 1)
            finally:
                FreeLibrary(lib._handle)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    try:
        unittest.main()
    finally:
        if not mem.kernel.QueryInformationJobObject(mem.job, 9, ct.byref(info), ct.sizeof(info), None):
            raise ct.WinError()
        print("job peak MiB", round(info.peak_job/mem.MiB, 2))
