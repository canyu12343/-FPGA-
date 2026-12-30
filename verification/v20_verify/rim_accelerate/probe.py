"""One-window, offline differential probe. No live registration or solver patch."""
from collections import Counter
from contextlib import contextmanager
import ctypes as ct
from functools import partial
import os
from pathlib import Path
import subprocess
import tempfile
from time import perf_counter_ns
from types import SimpleNamespace as NS

import numpy as np

from geometry_v11.joint import facets
from geometry_v11.optics import anchor, bootstrap, native
from geometry_v11.v19 import cold_groups, cold_seed, track_seed
from geometry_v11.v20.reentry import cold_math, fast_rim, parallel_nomination as pn
from geometry_v11.v20.reentry.cold_math import adapters, binding
from nomination_speed import fast_probes
from rim_batch import batch
from . import angles, vga

HERE = Path(__file__).resolve().parent
_bind = batch._bind


@contextmanager
def trial():
    """Compile the serial experimental kernels once. Never load at station startup."""
    import _ctypes
    if os.name != "nt" or ct.sizeof(ct.c_void_p) != 8 or not binding.COMPILER.is_file():
        raise RuntimeError("requires_local_windows_compiler")
    with tempfile.TemporaryDirectory(dir=HERE) as tmp:
        dll = Path(tmp)/"combined.dll"
        sources = (batch.HERE/"batch.cpp", fast_probes.HERE/"probe_grid.cpp", HERE/"tile_order.cpp")
        cmd = [binding.COMPILER, *binding.FLAGS, "-s", "-I", binding.BASE/"v19",
               "-I", binding.HERE, *sources, "-o", dll]
        subprocess.run(cmd, check=True, cwd=tmp, timeout=45, creationflags=subprocess.CREATE_NO_WINDOW,
                       env=dict(os.environ, TEMP=tmp, TMP=tmp, TMPDIR=tmp))
        lib = ct.CDLL(str(dll))
        worker = None
        try:
            p, i, d = ct.c_void_p, ct.c_int, ct.c_double
            lib.batch_profiles.argtypes = [p, p, i, p, p, i, i, p, p, p]
            lib.batch_transitions.argtypes = [p]*6+[d, i, i, p]
            lib.batch_profiles.restype = lib.batch_transitions.restype = i
            worker = Probe(lib)
            yield worker
        finally:
            if worker is not None:
                worker.closed = True
                worker.batch.lib = worker.tiles.select = None
                worker.probes.project = worker.probes.grid = worker.probes.energy = None
                worker._run = None
            _ctypes.FreeLibrary(lib._handle)


class Probe:
    def __init__(self, lib):
        self.closed = False
        self.batch = batch.Batch(lib)
        self.batch.self_check()
        self.probes = fast_probes.Probes(lib)
        self.tiles = vga.Tiles(lib)
        adapters._check_reduction()
        self._run = self._build()

    def _build(self, wrap=lambda key, f: f):
        # Limit the fast observations and strokes to the private chart. The
        # existing native rows class still calls its parent to obtain evidence.
        observations = NS(Local=anchor.bundle.Local, quantized_observations=self.tiles.observations)
        outlines = self.probes.outlines

        class Located(anchor.Linearization):
            __init__ = _bind(anchor.Linearization.__init__, bundle=observations,
                             lines=NS(extract=self.probes.extract))

        class Rows(adapters.Rows, Located):
            pass

        def attach(chart, kernels):
            if not cold_math.attach(chart, kernels):
                return False
            chart.nomination_linearizer = partial(Rows, kernels.point_rows)
            return True

        def providers(chart, *, grouped):
            lid, sides = cold_seed.probes(chart, grouped=grouped)
            return lid, (NS(accumulate=wrap("columns", vga.accumulate)) if sides else None)

        triples = _bind(cold_groups.triples, _fit_groups=wrap("profiles", self.batch.fit))
        groups = NS(modes=wrap("modes", cold_groups.modes), triples=wrap("ranking", triples))
        rim = NS(transitions=wrap("transitions", self.batch.transitions))

        def candidates(chart, eyes, columns, *, checkpoint):
            strips = angles.Strips(chart, eyes, chart.nomination_strip.args[0], outlines)
            source = _bind(fast_rim.candidates, cold_groups=groups, rim_seed=rim,
                           _best=wrap("angles", strips.best))
            return source(chart, eyes, columns, checkpoint=checkpoint)

        flat = _bind(facets.flat_challenge, bundle=observations)
        evaluate = _bind(bootstrap.evaluate, facets=NS(
            outlines=outlines, continuation=facets.continuation, flat_challenge=flat))
        fit = _bind(track_seed.fit_rows, bootstrap=NS(evaluate=wrap("geometry", evaluate)))
        return _bind(pn._compute, cold_seed=NS(prepare=cold_seed.prepare, probes=providers),
                     cold_math=NS(attach=attach), fast_rim=NS(candidates=candidates),
                     track_seed=NS(fit_rows=fit))

    @staticmethod
    def accepts(kind, chart, planes, kernels, use_native):
        return (kind == "rim" and type(chart) is native.Chart and use_native and kernels is not None
                and len(planes) == 4 and all(
                    type(a) is np.ndarray and a.shape == (480, 640)
                    and a.dtype == dtype and a.flags.c_contiguous and a.flags.aligned
                    for a, dtype in zip(planes, (np.uint16, np.bool_, np.uint8, np.uint8)))
                and all(type(chart.cam[k]) is float and np.isfinite(chart.cam[k])
                        for k in ("fx", "fy", "cx", "cy", "baseline_mm", "d_cx"))
                and 0. < chart.B <= 1.e6 and 1. <= chart.F <= 1.e6
                and 0. < chart.h <= 1.e6)

    def compute(self, kind, chart, planes, kernels, use_native, check):
        if self.closed:
            raise RuntimeError("expired_trial")
        args = kind, chart, planes, kernels, use_native
        fn = self._run if self.accepts(*args) else pn._compute
        return fn(*args, check)

    def measure(self, chart, planes, kernels, use_native, check, *, accelerated, cycles=False):
        """The same two-path signature and stage names as rim_batch.Batch.measure."""
        if self.closed:
            raise RuntimeError("expired_trial")
        args = chart, planes, kernels, use_native
        if not accelerated or not self.accepts("rim", *args):
            return self.batch.measure(*args, check, accelerated=False, cycles=cycles)
        self.batch.counts.clear()
        calls, times, activity = Counter(), Counter(), Counter()
        if cycles:
            kernel = ct.WinDLL("kernel32", use_last_error=True)
            kernel.GetCurrentThread.restype = ct.c_void_p
            thread = ct.c_void_p(kernel.GetCurrentThread())
            tick = ct.c_ulonglong()

            def read():
                if not kernel.QueryThreadCycleTime(thread, ct.byref(tick)):
                    raise ct.WinError(ct.get_last_error())
                return tick.value

        def wrap(key, fn):
            def run(*a, **kw):
                calls[key] += 1
                if cycles:
                    previous = read()
                begin = perf_counter_ns()
                try:
                    return fn(*a, **kw)
                finally:
                    times[key] += perf_counter_ns()-begin
                    if cycles:
                        activity[key] += read()-previous
            return run

        hits = wrap("total", self._build(wrap))("rim", *args, check)
        times["ranking"] -= times["profiles"]
        if cycles:
            activity["ranking"] -= activity["profiles"]
        return hits, dict(ms={k: round(t/1.e6, 4) for k, t in times.items()},
                          mcycles={k: round(t/1.e6, 4) for k, t in activity.items()},
                          calls=dict(calls), work=dict(self.batch.counts))
