"""Automatic discovery and same-frame metrology, with no persistent images."""
from collections import Counter, deque
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
import time
import numpy as np
from .. import field_corner, field_rim, measure, stationary
from ..joint import current, inference
from ..optics import bootstrap, native
from ..panels import need
from . import inspection, tracking


from . import cadence


def prime(raw, cam, *, accelerated):
    """Discover and attach current-frame witnesses to a static seed."""
    if accelerated:
        start = bootstrap.initialize(raw, cam)
        record = start.result
        model = record["unassisted"]
        if "dims" not in model:
            return None, record
        engine = current.Refit(start.chart, start.evidence.eyes, *start.evidence.observed, model)
    else:
        record = inference.run(raw, cam)
        model = record["unassisted"]
        if "dims" not in model:
            return None, record
        support = record["floor"]
        chart = field_corner.Chart((support["normal"], support["height_mm"]), cam)
        eyes = field_rim.data8(raw)[:2]
        engine = current.Refit(chart, eyes, *field_corner.observed(raw), model)
    return engine, record


def confirm(raw, cam, model, engine):
    """The same image and frame packet must support both sides of the hull."""
    from ..quality import solid_evidence, visibility
    visibility.check(raw, cam, model)
    eyes, observed = solid_evidence.observations(raw)
    return solid_evidence.check(model, cam, eyes, observed, refit=engine)


def guarded(raw, cam, *, accelerated):
    """Keep the solver separate from the physical evidence needed to release a hull."""
    engine, row = prime(raw, cam, accelerated=accelerated)
    if engine is None:
        return None, row
    confirm(raw, cam, row["unassisted"], engine)
    return engine, row


def initialize(geom, frames):
    start = time.perf_counter()
    try:
        raw, _ = cadence.frames8(frames, geom)
        engine, record = guarded(raw, measure.camera(geom), accelerated=native.connect())
        if engine is None:
            cause = next((entry.get("reason") for entry in (record["floor"], record["unassisted"])
                          if entry.get("reason")), "missing_views")
            raise ValueError(cause)
    except measure.NUMERIC as exc:
        return None, str(exc)[:72], 1000.*(time.perf_counter()-start)
    return engine, "", 1000.*(time.perf_counter()-start)


@dataclass
class Seed:
    engine: object
    frame: int
    tick: int
    started: float
    solve_ms: float


class Automatic:
    """Only the stream thread changes state. Worker never publishes to a viewer."""
    def __init__(self, geom):
        self.geom = geom
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="find-solid")
        self.job = self.pending = self.live = self.last = None
        self.serial, self.votes, self.failures = 0, 0, 0
        self.next = 0.
        self.reason = ""
        self.stats = Counter()
        self.elapsed = deque(maxlen=5000)
        self.warmup = deque(maxlen=500)
        self.shapes = deque(maxlen=5000)
        self.thumbnail = None

    def reset(self):
        self.serial += 1
        self.live = self.last = self.thumbnail = None
        self.votes = self.failures = 0
        self.next = 0.
        self.reason = ""

    def advance(self, now):
        if not self.job or not self.job.done():
            return
        result, reason, elapsed = self.job.result()
        token, frame, tick, start = self.pending
        self.job = self.pending = None
        self.warmup.append(elapsed)
        if token != self.serial or now-start > 12.:
            self.stats["orphaned"] += 1
            return
        if result is None:
            self.reason = reason
            self.stats["rejected_"+reason] += 1
            self.next = now+4.
            return
        self.live = Seed(result, frame, tick, start, elapsed)
        self.stats["seeds"] += 1
        self.votes = self.failures = 0
        self.reason = ""

    def launch(self, now, ring, img):
        if self.job or self.live or len(ring) != 8:
            return
        if now < self.next:
            if self.thumbnail is None or now < self.next-3.5:
                return
            a = img[::6, ::6].astype("i2")-self.thumbnail
            if np.mean(abs(a-np.median(a)) > 18) < .013:
                return
        try:
            cadence.order(ring, self.geom)
        except measure.NUMERIC:
            return
        last = ring[-1]
        self.thumbnail = img[::6, ::6].astype("i2")
        self.pending = self.serial, last["frame_id"], last["certificate"]["tick"], now
        self.job = self.pool.submit(initialize, self.geom, tuple(ring))
        self.stats["attempts"] += 1

    def update(self, ring, meta, data):
        now = time.perf_counter()
        self.stats["iterations"] += 1
        f = meta["frame"]
        try:
            tracking.allowed(meta)
            need(ring and f["id"] == ring[-1]["frame_id"] and
                 f["crc"] == ring[-1]["crc32"], "frame_mismatch")
        except measure.NUMERIC as exc:
            self.reset()
            return dict(state="unavailable", reason=str(exc)[:72])
        seq = tracking.lineage(meta)
        if self.last:
            code, previous, tick = self.last
            elapsed = int(f["tick"])-tick
            count = (f["id"]-previous) & 0xffffffff
            if seq != code or not 0 < count <= 4 or not 0 < elapsed < 4500000:
                self.reset()
        self.last = seq, f["id"], int(f["tick"])
        self.advance(now)
        self.launch(now, ring, data[0])
        if not self.live:
            return dict(state="discovering" if self.job else "waiting", reason=self.reason)
        seed = self.live
        try:
            need(0 < ((f["id"]-seed.frame) & 0xffffffff) < 0x80000000 and int(f["tick"]) > seed.tick,
                 "not_a_new_frame")
            box = seed.engine.update(data[:2], data[2], data[3])
        except measure.NUMERIC as exc:
            self.stats["lost"] += 1
            self.reason = str(exc)[:72]
            self.votes = 0
            self.failures += 1
            if self.failures >= 3 or self.reason in ("different_surface", "changed_surface"):
                self.live = None
                self.next = now+.2
                self.thumbnail = None
            return dict(state="lost", reason=self.reason)
        self.failures = 0
        self.votes += 1
        self.elapsed.append(1000.*(time.perf_counter()-now))
        if self.votes < 2:
            return dict(state="checking")
        self.stats["published"] += 1
        self.shapes.append([*box["dims"], box["rig_range_mm"]])
        return dict(state="live", frame=f["id"], crc=f["crc"], initial=seed.frame, box=box,
                    seed_ms=seed.solve_ms, live_ms=self.elapsed[-1], support=self.votes)

    def report(self):
        from .stream import quantiles
        return dict(counts=dict(self.stats), update_ms=quantiles(self.elapsed),
                    initialize_ms=quantiles(self.warmup), sides_range=quantiles(self.shapes))

    def close(self):
        self.pool.shutdown(wait=True, cancel_futures=True)
        self.reset()
