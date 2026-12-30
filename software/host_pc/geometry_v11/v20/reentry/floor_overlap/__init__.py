"""Isolated same-window E99 trial. No hook is installed on import."""
from functools import lru_cache
import os
from pathlib import Path
from threading import Thread
from time import perf_counter_ns
from types import MappingProxyType, SimpleNamespace

import numpy as np

from ....optics import native, support
from ....panels import need
from .. import cold_math, ground
from ..cold_math.tiles import Sampler
from . import _geometry, _resources

SWITCH = "PG200_FLOOR_OVERLAP"
GROUND_SHA256 = "e0ae956b4f6f75662a0e2ce90b459674a3d4897be7bac39c88111751c224d9d6"


@lru_cache(maxsize=1)
def _compatible():
    return cold_math.digest(Path(ground.__file__)) == GROUND_SHA256


def _admission(evidence, numeric):
    if not _compatible():
        return "ground_changed"
    if native.LIB is None or numeric.kernel is None:
        return "native_not_ready"
    library = cold_math.load()
    if library is None or numeric.kernel is not library.tile_votes:
        return "other_sampler"
    for a, dtype in ((evidence.med, np.uint16), (evidence.pairs, np.bool_)):
        if (type(a) is not np.ndarray or a.dtype != dtype or a.shape != (3, 480, 640)
                or not a.flags.aligned or not a.flags.c_contiguous):
            return "layout"
    if np.geterrcall() is not None:
        return "error_callback"
    return _resources.unavailable(evidence.pairs)


def _read_only(a):
    view = a.view()
    view.flags.writeable = False
    return view


def _elapsed(start):
    return (perf_counter_ns() - start) / 1.e6


class _Stage:
    """Read only after join. Defer numerical errors to their serial position."""
    error = value = None
    ms = 0.

    def run(self, operation, errors, background=False):
        start = perf_counter_ns()
        try:
            with np.errstate(**errors):
                self.value = operation()
        except BaseException as exc:
            if not background and not isinstance(exc, Exception):
                raise
            self.error = exc
        finally:
            self.ms = _elapsed(start)

    def result(self):
        if self.error is not None:
            raise self.error
        return self.value

    def release(self):
        # An unconsumed peer failure may hold a traceback into the burst.
        self.error = self.value = None


def _prepare(first, second, build, audit):
    """One temporary helper plus the caller. Only the caller edits audit."""
    a, b, full = _Stage(), _Stage(), _Stage()
    errors = np.geterr()
    start = perf_counter_ns()
    worker = Thread(target=a.run, name="e99-floor-half",
                    args=(first, errors, True), daemon=False)
    try:
        worker.start()
    except (RuntimeError, OSError, MemoryError):
        # No numerical task has started. Keep the original serial path.
        audit.update(reason="thread_unavailable")
        return None
    try:
        audit.update(active=True, reason="parallel", drained=False)
        full.run(build, errors)
        b.run(second, errors)
    finally:
        waiting = perf_counter_ns()
        worker.join()
        audit.update(first_ms=a.ms, second_ms=b.ms, table_ms=full.ms,
                     drained=True, join_ms=_elapsed(waiting), prepare_ms=_elapsed(start))
    return a, b, full


def _consume(stage, log, trace):
    # Reproduce tiles._sample's setdefault and layout override in slot order.
    if log.get("ground_backend") == "reference_layout":
        trace["ground_backend"] = "reference_layout"
    elif "ground_backend" in log:
        trace.setdefault("ground_backend", log["ground_backend"])
    return stage.result()


def fit(evidence, cam, motion, *, numeric=None):
    """Explicit replacement for local.ground.fit in an isolated E99 trial.

    The caller must retain exclusive ownership of the verified evidence for
    this synchronous call. Only read-only views reach the two calculations.
    """
    if type(numeric) is not Sampler:
        return ground.fit(evidence, cam, motion, numeric=numeric)
    start = perf_counter_ns()
    requested = os.environ.get(SWITCH) == "1"
    audit = numeric.trace["floor_overlap"] = dict(
        requested=requested, active=False, reason="disabled", drained=True)
    try:
        if not requested:
            return ground.fit(evidence, cam, motion, numeric=numeric)
        audit["reason"] = "motion_gate"
        need(0. <= motion <= 1., "moved_surface")
        audit["reason"] = "admission"
        reason = _admission(evidence, numeric)
        if reason:
            audit["reason"] = reason
            return ground.fit(evidence, cam, motion, numeric=numeric)

        ev = SimpleNamespace(med=_read_only(evidence.med), pairs=_read_only(evidence.pairs))
        camera = MappingProxyType(cam)
        left, right = Sampler(numeric.kernel, {}), Sampler(numeric.kernel, {})
        pending = _prepare(
            lambda: support.dense(ev, 1, camera, numeric=left),
            lambda: support.dense(ev, 2, camera, numeric=right),
            lambda: _geometry.table(ev, camera), audit)
        if pending is None:
            return ground.fit(evidence, cam, motion, numeric=numeric)
        try:
            a, b, full = pending
            halves = [_consume(a, left.trace, numeric.trace),
                      _consume(b, right.trace, numeric.trace)]
            begin = perf_counter_ns()
            try:
                return _geometry.finish(ev, camera, motion, numeric, halves, full)
            finally:
                audit["finish_ms"] = _elapsed(begin)
        finally:
            for stage in pending:
                stage.release()
    finally:
        audit["wall_ms"] = _elapsed(start)
