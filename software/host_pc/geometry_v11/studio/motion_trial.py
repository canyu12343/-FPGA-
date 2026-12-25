"""Operator-cued, metadata-only check of an existing live stream.

Time is measured at the workstation. There is no reference sensor for an
operator's hands. A phase is a request, not proof of a particular motion.
The observer never keeps the ring or packet and never drives the solver.
"""
from collections import Counter, deque
import math
import threading
import time

from . import cadence

STEPS = (("before", 5), ("slide", 3), ("still", 7), ("remove", 2), ("empty", 3))
DURATION = sum(v for _, v in STEPS)
MASK = (1 << 32) - 1
CLOCK_MASK = (1 << 64) - 1


def category(solid):
    reason = solid.get("reason")
    if reason in {"weak_floor_consensus", "partial_floor", "no_lower_span", "no_horizontal_span",
                  "wall_or_ceiling", "disconnected_floor"}:
        return "floor"
    if reason in {"changed_surface", "different_surface", "moved_surface", "moving_box"}:
        return "motion"
    if reason in {"missing_views", "lost_second_surface", "insufficient_views", "unresolved_outer_edge",
                  "too_few_optical_lines", "side_reaches_border", "single_plane_explains_corner"}:
        return "views"
    if reason in {"discontinuity", "unsynchronized", "unverified_locator", "stale_frame"}:
        return "stream"
    if reason == "poor_signal":
        return "light"
    if solid.get("state") in ("checking", "discovering"):
        return "checking"
    return "rejected" if reason else "waiting"


def validated(frame, solid):
    """Only count a current-frame release after a strictly earlier seed."""
    if solid.get("state") != "live":
        return False
    seed = solid.get("initial")
    box = solid.get("box") or {}
    return (type(seed) is int and 0 <= seed <= MASK and 0 < (frame["id"]-seed) & MASK < 1 << 31
            and solid.get("frame") == frame["id"] and solid.get("crc") == frame["crc"]
            and box.get("fresh") is True and solid.get("support", 0) >= 2
            and len(box.get("dims", ())) == 3
            and all(math.isfinite(float(v)) and float(v) > 0. for v in box["dims"]))


class Phase:
    def __init__(self, name, start, seconds):
        self.name, self.start, self.seconds = name, start, seconds
        self.total = self.faces = self.boxes = self.skips = self.run = self.longest = 0
        self.first = self.first_box = self.first_new = None
        self.reasons = Counter()

    def accept(self, now, item, step):
        fid = item["frame"]["id"]
        if self.first is None:
            self.first = fid
        self.total += 1
        self.skips += step-1
        plane = item.get("tracking") or {}
        self.faces += int(bool(plane.get("stable")) and plane.get("plane") is not None)
        solid = item.get("solid") or {}
        if not validated(item["frame"], solid):
            self.run = 0
            if solid.get("state") == "live":
                self.reasons["lineage"] += 1
                return False
            self.reasons[category(solid)] += 1
            return True
        self.boxes += 1
        self.run = self.run+1 if step == 1 else 1
        self.longest = max(self.longest, self.run)
        elapsed = round(1000.*(now-self.start))
        if self.first_box is None:
            self.first_box = elapsed
        if self.first_new is None and (solid["initial"]-self.first) & MASK < 1 << 31:
            # The last frame of the seed window has entered this phase.
            # Its first seven exposures might still precede the phase.
            if (solid["initial"]-self.first) & MASK >= 7:
                self.first_new = elapsed
        return True

    def summary(self, at):
        span = min(self.seconds, max(0., at-self.start))
        return dict(name=self.name, seconds=round(span, 3), analysed=self.total, faces=self.faces,
                    boxes=self.boxes, first_ms=self.first_box, fresh_seed_ms=self.first_new,
                    id_skips=self.skips, longest=self.longest, reasons=dict(self.reasons))


class MotionTrial:
    def __init__(self, clock=time.perf_counter):
        self.clock = clock
        self.lock = threading.Lock()
        self.sequence = 0
        self.running = False
        self.last_input = None
        self.results = deque(maxlen=12)

    def start(self):
        with self.lock:
            now = self.clock()
            self._expire(now)
            if self.running:
                return dict(state="busy")
            if self.last_input is None or now-self.last_input > .4:
                return dict(state="no_stream")
            self.sequence += 1
            self.running = True
            self.started = self.last_pulse = self.last_sample = now
            self.flags = set()
            self.previous = self.chart = None
            self.phases = []
            offset = 0
            for step, seconds in STEPS:
                self.phases.append(Phase(step, now+offset, seconds))
                offset += seconds
            return self._read(now)

    def _read(self, now):
        if not self.running:
            return dict(self.results[-1], sequence=self.sequence) if self.results else dict(state="idle")
        p = self._phase(now)
        return dict(state="active", sequence=self.sequence, phase=p.name,
                    remaining_ms=max(0, round(1000.*(p.start+p.seconds-now))),
                    elapsed_ms=round(1000.*(now-self.started)), seconds=DURATION,
                    analysed=p.total, boxes=p.boxes)

    def _phase(self, now):
        return next(p for p in reversed(self.phases) if p.start <= now)

    def _finish(self, now, reason=None):
        self.running = False
        end = min(now, self.started+DURATION)
        if reason:
            self.flags.add(reason)
        elif end-self.last_sample > .4 or any(p.total < 2 for p in self.phases):
            self.flags.add("gap")
        self.results.append(dict(state="stopped" if reason else "done", valid=not self.flags,
                            seconds=round(end-self.started, 3), flags=sorted(self.flags),
                            steps=[p.summary(end) for p in self.phases],
                            cue_based=True, motion_verified=False, stored_images=False))

    def _expire(self, now):
        if self.running:
            if min(self.started+DURATION, now)-self.last_pulse > 1.:
                self._finish(now, "guide")
            elif now >= self.started+DURATION:
                self._finish(now)

    def dispatch(self, action, sequence):
        with self.lock:
            if sequence != self.sequence or not self.sequence:
                return dict(state="stale")
            now = self.clock()
            self._expire(now)
            if self.running:
                if action == "stop":
                    self._finish(now, "cancel")
                elif action == "pulse":
                    self.last_pulse = now
                else:
                    raise ValueError("action")
            return self._read(now)

    def reports(self):
        with self.lock:
            now = self.clock()
            self._expire(now)
            if self.running:
                self._finish(now, "shutdown")
            return dict(total=self.sequence, recent=list(self.results))

    def observe(self, generation, ring, meta):
        # Called after publish. Inspect metadata only, never retain the packet.
        with self.lock:
            try:
                now = self.clock()
                self._expire(now)
                if meta.get("origin") != "hardware" or meta.get("live") is not True:
                    self.last_input = None
                    if self.running:
                        self._finish(now, "source")
                    return
                if not 0 <= meta["age_ms"] <= 400:
                    self.last_input = None
                    if self.running:
                        self.flags.add("age")
                    return
                self.last_input = now
                if not self.running:
                    return
                f, last = meta["frame"], ring[-1]
                fid, tick = int(f["id"]), int(f["tick"])
                kind = meta.get("capture_class", 30)
                identity = (f["cal"], f["epoch"], f["generation"], generation, kind)
                if (generation != meta["rx_generation"] or fid != last["frame_id"]
                        or f["crc"] != last["crc32"] or tick != last["certificate"]["tick"]
                        or (self.chart is not None and self.chart != identity)):
                    self._finish(now, "lineage")
                    return
                self.chart = identity
                step = 1
                if self.previous is not None:
                    step = (fid-self.previous[0]) & MASK
                    dt = (tick-self.previous[1]) & CLOCK_MASK
                    if not cadence.interval(dt, step, kind, .024, .047):
                        self._finish(now, "interval")
                        return
                    if dt > .4*cadence.CLOCK:
                        self.flags.add("gap")
                if now-self.last_sample > .4:
                    self.flags.add("gap")
                self.previous = fid, tick
                self.last_sample = now
                if not self._phase(now).accept(now, meta, step):
                    self._finish(now, "lineage")
            except (KeyError, IndexError, ArithmeticError, TypeError, ValueError, AttributeError):
                self.last_input = None
                if self.running:
                    self._finish(self.clock(), "malformed")
