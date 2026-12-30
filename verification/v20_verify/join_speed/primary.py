"""Profile the primary wall owner using already computed synthetic helper replies."""
from functools import partial
from pathlib import Path
import site
import sys
from time import perf_counter_ns
import zlib

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent), str(HERE.parents[2]/"software/host_pc")]
from join_speed import guard

if __name__ == "__main__":
    guard.reserve()
if site.getusersitepackages() not in sys.path:
    sys.path.append(site.getusersitepackages())

from rim_batch.test_batch import scene
from join_speed.test_join import exact
from join_speed.trace_join import Timed
from geometry_v11.optics import native
from geometry_v11.v19 import cold_seed
from geometry_v11.v19.work_cut import Retired, uninterrupted
from geometry_v11.v20.reentry import cold_math, fast_rim, fold, parallel_nomination as pn
from udp_contest_v9 import DTYPE
import cv2
import numpy as np


class Ready:
    """Model zero wait only. Validate the ordinary control tags and source bytes."""
    def __init__(self, kind, source, answer, cost):
        self.kind, self.source = kind, source
        self.answer, self.cost = answer, cost
        self.tag = None

    def send(self, message):
        if self.tag is not None:
            raise RuntimeError("reply pending")
        self.tag = message[0]
        pn._check(self.source, self.tag)

    def poll(self, timeout):
        return self.tag is not None

    def recv(self):
        tag, self.tag = self.tag, None
        pn._check(self.source, tag)
        return self.kind, tag, "ok", self.answer, self.cost


def window(stripes):
    chart, _, (q, ok, left, right) = scene(stripes)
    buf = np.zeros((8, 480, 640), dtype=DTYPE)
    for i, f in enumerate(buf):
        f["disp_q"] = np.where(ok, q+np.uint16(i % 2), 0)
        f["conf"] = ok.astype("u1")*194
        f["left"] = f["raw_left"] = left
        f["right"] = f["raw_right"] = right
        f["raw_left"][0, 0] = i
        f["raw_right"][0, 0] = 17+i
    buf.flags.writeable = False
    frames = tuple(buf)
    if len({zlib.crc32(f) for f in frames}) != 8:
        raise RuntimeError("bad fixture")
    return chart, frames, native.Evidence(frames)


def bench(stripes=False):
    guard.check()
    kernels = cold_math.load()
    if kernels is None or not native.connect():
        raise RuntimeError("requires_registered_vga_math")
    chart, frames, ev = window(stripes)
    inputs = *ev.observed, *ev.eyes
    for a in inputs:
        a.flags.writeable = False
    helpers = []
    for kind in pn.KINDS:
        guard.check()
        t = perf_counter_ns()
        result = pn._compute(kind, chart, inputs, kernels, True, uninterrupted)
        helpers.append((result, (perf_counter_ns()-t)/1.e6))

    def owner(use_trace, cut=None):
        guard.check()
        source = bytearray(pn.SIZE)
        pipes = [Ready(kind, source, *result) for kind, result in zip(pn.KINDS, helpers)]
        base = pn.Channel(pipes, source)
        channel = Timed(base) if use_trace else base
        nominee = cold_seed.prepare(chart, ev.eyes)
        if not cold_math.attach(nominee, kernels):
            raise RuntimeError("missing_nomination_backend")
        _, probes = cold_seed.probes(nominee, grouped=True)
        trace = {"nomination_backend": "native"}
        log, rows = [], []

        def checkpoint(stage):
            log.append(stage)
            if stage == cut:
                raise Retired(stage)

        def partition(hits):
            rows.extend(hits)
            return hits

        options = dict(extra=partial(fast_rim.candidates, checkpoint=checkpoint),
                       full_face=lambda box: fold.confirm(box, chart.cam, ev), partition=partition)
        try:
            lid, sides = channel.search(chart, nominee, ev, frames, probes, options, checkpoint, trace)
            del sides["ms"]
            record = "returned", lid, sides, rows, log
        except Retired as exc:
            record = "retired", str(exc), rows, log
        if any(source) or any(p.tag is not None for p in pipes):
            raise RuntimeError("unreclaimed_helper")
        return record, channel.last if use_trace else None

    original, _ = owner(False)
    measured, stats = owner(True)
    exact(original, measured)
    if stats["attempted_fits"] != len(stats["completed_fits_ms"]):
        raise AssertionError("missing row interval")
    if not stripes:
        a, _ = owner(False, "columns")
        b, _ = owner(True, "columns")
        exact(a, b)
        if b[:2] != ("retired", "columns"):
            raise AssertionError("lost cancellation")
    print("printed" if stripes else "plain", stats, flush=True)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    bench("--printed" in sys.argv)
    print(guard.check())
