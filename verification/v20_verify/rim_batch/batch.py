"""Local differential probe. Never patches or configures a production helper."""
from collections import Counter
from contextlib import contextmanager
import ctypes as ct
import os
from pathlib import Path
import subprocess
import tempfile
from time import perf_counter_ns
from types import FunctionType, SimpleNamespace

import cv2
import numpy as np

from geometry_v11 import field_edges
from geometry_v11.joint import uprights
from geometry_v11.v19 import cold_groups, cold_kernel, cold_seed, track_seed
from geometry_v11.v20.reentry import fast_rim, parallel_nomination, rim_seed
from geometry_v11.v20.reentry.cold_math import binding

HERE = Path(__file__).resolve().parent


def _bind(f, **replace):
    clone = FunctionType(f.__code__, dict(f.__globals__, **replace), f.__name__,
                         f.__defaults__, f.__closure__)
    clone.__kwdefaults__ = f.__kwdefaults__
    return clone


@contextmanager
def trial():
    """Build once in this directory. Discard all code and data at exit."""
    import _ctypes
    if os.name != "nt" or ct.sizeof(ct.c_void_p) != 8 or not binding.COMPILER.is_file():
        raise RuntimeError("requires the local Windows x64 cold_math compiler")
    with tempfile.TemporaryDirectory(dir=HERE) as temp:
        dll = Path(temp)/"probe.dll"
        cmd = [binding.COMPILER, *binding.FLAGS, "-s", "-I", binding.BASE/"v19",
               "-I", binding.HERE, HERE/"batch.cpp", binding.HERE/"point_rows.cpp", "-o", dll]
        subprocess.run(cmd, check=True, timeout=30, cwd=temp,
                       env=dict(os.environ, TMP=temp, TEMP=temp, TMPDIR=temp),
                       creationflags=subprocess.CREATE_NO_WINDOW)
        lib = ct.CDLL(str(dll))
        try:
            p, i, d = ct.c_void_p, ct.c_int, ct.c_double
            lib.batch_profiles.argtypes = [p, p, i, p, p, i, i, p, p, p]
            lib.batch_transitions.argtypes = [p]*6 + [d, i, i, p]
            lib.batch_profiles.restype = lib.batch_transitions.restype = i
            lib.strip_boundary.argtypes = [p]*8 + [i, i, d, ct.POINTER(d)]
            lib.point_rows.argtypes = [p, p, ct.c_size_t, p, ct.c_size_t, p, p, p]
            lib.strip_boundary.restype = lib.point_rows.restype = i
            probe = Batch(lib)
            probe.self_check()
            yield probe
        finally:
            _ctypes.FreeLibrary(lib._handle)


class Batch:
    def __init__(self, lib):
        self.lib = lib
        self.counts = Counter()
        self.triples = _bind(cold_groups.triples, _fit_groups=self.fit)
        self.candidates = self._source(True)
        self.compute = _bind(parallel_nomination._compute,
                             fast_rim=SimpleNamespace(candidates=self.candidates))

    def self_check(self):
        # Do not time or publish proposals with an unknown reduction order.
        rng = np.random.default_rng(131)
        chart = SimpleNamespace(F=507.)
        mid = np.array([0., -0., 2., 2.])
        for n in (6, 7, 8, 9, 16, 17, 63, 127, 128, 129, 181, 257, 384):
            args = (chart, rng.integers(-100, 100, n).astype(float), rng.uniform(22., 32., n),
                    rng.random(n), mid-80., mid, mid+90.)
            original = cold_groups._fit_groups(*args)
            candidate = self.fit(*args)
            if any(a.tobytes() != b.tobytes() for a, b in zip(original, candidate)):
                raise RuntimeError("unverified_numpy_reduction")
        if self.counts["profile_batches"] != 13:
            raise RuntimeError("profile_check_bypassed")
        self.counts.clear()

    def fit(self, chart, x, d, priority, xl, xm, xr):
        def original():
            self.counts["profile_fallback"] += 1
            return cold_groups._fit_groups(chart, x, d, priority, xl, xm, xr)

        if (not all(type(a) is np.ndarray and a.ndim == 1 and a.dtype == np.float64
                    and np.isfinite(a).all() for a in (x, d, priority, xl, xm, xr))
                or not 6 <= len(x) <= 384 or not 1 <= len(xm) <= 220
                or not x.shape == d.shape == priority.shape or not xl.shape == xm.shape == xr.shape
                or type(chart.F) not in (float, np.float64) or not 1. <= chart.F <= 1.e6
                or d.min() <= 0. or d.max() >= 1000. or priority.min() < 0. or priority.max() > 1.
                or not ((xl < xm) & (xm < xr)).all()
                or any(np.abs(a).max() > 1.e6 for a in (x, xl, xm, xr))):
            return original()
        # Keep the platform's exact transcendental operations and array shapes.
        b = xm[:, None, None]
        phi = np.linspace(.13, 1.44, 19)[None, :, None]-np.arctan(b/chart.F)
        tan = np.tan(phi)
        _, roots, key = np.unique(xm.view(np.uint64), return_index=True, return_inverse=True)
        if len(roots) > 12:
            return original()
        b, tan = b[roots], tan[roots]
        slope = np.where(x < b, 1./(b+chart.F*tan), -tan/(chart.F-b*tan))
        factor = 1.+slope*(x-b)
        inferred = d/np.maximum(factor, .10)
        if (not np.isfinite(factor).all() or np.abs(factor).max() > 1.e12
                or not 0. < inferred.min() <= inferred.max() < 1.e4):
            return original()
        xd, w, edges, factor, inferred = map(cold_kernel._double, (
            np.stack((x, d)), priority, np.column_stack((xl, xm, xr)), factor, inferred))
        groups = np.require(key.reshape(-1), dtype=np.int32, requirements=("C", "A"))
        out = np.empty((len(xm), 3, 19))
        saved = self.lib.batch_profiles(xd.ctypes.data, w.ctypes.data, len(x), edges.ctypes.data,
                                        groups.ctypes.data, len(xm), len(roots), factor.ctypes.data,
                                        inferred.ctypes.data, out.ctypes.data)
        if saved < 0:
            raise RuntimeError("unexpected_profile_layout")
        self.counts.update(profile_batches=1, triples=len(xm), equivalent_masks=saved,
                           profile_lanes=len(xm)*19*len(x))
        return (*(out[:, k, :].copy() for k in range(3)), phi)

    def _scores(self, chart, eyes, columns, mode):
        x0, x1 = mode.span
        h, d = mode.height, mode.disparity
        pad = max(12., .20*(x1-x0))
        grid = np.arange(np.floor(x0-pad)-3, np.ceil(x1+pad)+3, .5)
        ids = mode.columns
        z = np.interp(grid, columns.x[ids], np.clip(columns.disparity[ids], d*.85, d*1.15))
        z = cv2.GaussianBlur(z[None], (41, 1), 6.)[0]
        reach = min(6, int(np.ceil(.15*d)))
        level = chart.h-h*np.linspace(.10, .90, 51)
        model = cold_kernel._model(chart, eyes)
        cold_kernel.need(0 < len(grid) < 32767, "invalid_probe")
        grid, z, level = map(cold_kernel._double, (grid, z, level))
        if not (level.shape == (51,) and z.shape == grid.shape and grid.ndim == 1):
            raise RuntimeError("unexpected_column_layout")
        scores = np.zeros(len(grid)-4)
        rc = self.lib.batch_transitions(*(a.ctypes.data for a in (model, *eyes, grid, z, level)),
                                        chart.B, len(grid), reach, scores.ctypes.data)
        if rc == 1:
            raise RuntimeError("invalid projection model")
        cold_kernel.need(rc == 0, "chart_behind_camera")
        self.counts.update(scans=1, stereo_projections=len(grid)*51*(2*reach+1))
        return grid[2:-2], scores, pad

    def transitions(self, chart, eyes, columns, mode):
        if (type(chart) is not cold_seed.Nomination or "cold_columns" in vars(chart)
                or type(mode) is not uprights.Mode or not cold_groups._standard(columns)
                or not all(type(t) in (float, np.float64) and np.isfinite(t) and t > 0.
                           for t in (mode.disparity, mode.height, chart.h, chart.B))
                or any(type(im) is not np.ndarray for im in eyes)):
            self.counts["scan_fallback"] += 1
            return rim_seed.transitions(chart, eyes, columns, mode)
        x0, x1 = mode.span
        x, scores, pad = self._scores(chart, eyes, columns, mode)
        # Preserve the two reservation zones and their original peak ordering.
        peaks = []
        for cap, ok in ((3, abs(x-x0) <= pad), (6, abs(x-x1) <= pad),
                        (12, (x > x0) & (x < x1))):
            for pos, strength in field_edges.peak_list(scores, x, ok & (scores > .06), 1.5, 12):
                if all(abs(pos-p[0]) > 2. for p in peaks):
                    peaks.append((pos, strength))
                if len(peaks) >= cap:
                    break
        return peaks

    def _source(self, accelerated, wrap=lambda _key, f: f):
        scan = self.transitions if accelerated else rim_seed.transitions
        fit = self.fit if accelerated else cold_groups._fit_groups
        triples = _bind(cold_groups.triples, _fit_groups=wrap("profiles", fit))
        groups = SimpleNamespace(modes=wrap("modes", cold_groups.modes), triples=wrap("ranking", triples))
        return _bind(fast_rim.candidates, cold_groups=groups, _best=wrap("angles", fast_rim._best),
                     rim_seed=SimpleNamespace(transitions=wrap("transitions", scan)))

    def measure(self, chart, planes, kernels, use_native, check, *, accelerated, cycles=False):
        """Offline, parent-owned VGA inputs only. See README for inclusive timings."""
        self.counts.clear()
        runtime, calls, activity = Counter(), Counter(), Counter()
        if cycles:
            kernel = ct.WinDLL("kernel32", use_last_error=True)
            kernel.GetCurrentThread.restype = ct.c_void_p
            this = ct.c_void_p(kernel.GetCurrentThread())
            tick = ct.c_ulonglong()

            def read():
                if not kernel.QueryThreadCycleTime(this, ct.byref(tick)):
                    raise ct.WinError(ct.get_last_error())
                return tick.value

        def wrap(key, func):
            def run(*args, **kw):
                calls[key] += 1
                if cycles:
                    before = read()
                t = perf_counter_ns()
                try:
                    return func(*args, **kw)
                finally:
                    runtime[key] += perf_counter_ns()-t
                    if cycles:
                        activity[key] += read()-before
            return run

        def probes(*args, **kw):
            lid, sides = cold_seed.probes(*args, **kw)
            if sides is not None:
                sides = SimpleNamespace(accumulate=wrap("columns", sides.accumulate))
            return lid, sides

        source = self._source(accelerated, wrap)
        bootstrap = SimpleNamespace(evaluate=wrap("geometry", track_seed.bootstrap.evaluate))
        fitted = _bind(track_seed.fit_rows, bootstrap=bootstrap)
        compute = _bind(parallel_nomination._compute,
                        cold_seed=SimpleNamespace(prepare=cold_seed.prepare, probes=probes),
                        fast_rim=SimpleNamespace(candidates=source),
                        track_seed=SimpleNamespace(fit_rows=fitted))
        hits = wrap("total", compute)("rim", chart, planes, kernels, use_native, check)
        runtime["ranking"] -= runtime["profiles"]
        if cycles:
            activity["ranking"] -= activity["profiles"]
        return hits, dict(ms={k: round(t/1.e6, 4) for k, t in runtime.items()},
                          mcycles={k: round(t/1.e6, 4) for k, t in activity.items()},
                          calls=dict(calls), work=dict(self.counts))
