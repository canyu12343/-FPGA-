"""Independent eight-exposure observations for the live station.

Only acquisition and operator events enter here. No label, file path, estimated
depth or dimension from the browser can enter a reconstruction.
"""
from collections import Counter
from dataclasses import dataclass
import secrets
import threading
import time
import numpy as np
from udp_contest_v9 import DTYPE
from .. import burst, capture_scope, dashboard as d, field_solve, measure as m, stationary, turn
from ..field_lab import solve
from ..panels import need
from . import tracking, observability, ground_link


def frames8(frames, geom):
    stationary.order(frames)
    raw = []
    for f in frames:
        geom.identity(f)
        cert = f["certificate"]
        need(abs(cert["skew_lines"]) <= 1., "unsynchronized")
        need(cert["loc_ok"] and not cert["loc_error"], "unverified_locator")
        description = m.describe(f)
        need(not description["dark"] and not description["dim"], "poor_signal")
        raw.append(np.frombuffer(f["raw"], DTYPE).reshape(480, 640))
    motion = burst.check([(r["raw_left"].copy(), r["raw_right"].copy()) for r in raw])
    need(motion <= 1., "moved_surface")
    return raw, motion


def visibility(face, cam):
    """Which side could have a common stereo silhouette, if the parcel is a cuboid?"""
    c = np.asarray(face["corners"])
    span = c[[1, 3]]-c[0]
    lengths = np.linalg.norm(span, axis=1)
    observers = np.array([[0., 0., 0.], [cam["baseline_mm"], 0., 0.]])
    eye = (observers-c.mean(0))@(span/lengths[:, None]).T
    margin = np.maximum(np.min(eye, axis=0), -np.max(eye, axis=0))-lengths*.5
    # If both pinholes are inside a span, neither side can be identified
    # along that axis from the silhouette. Positive margin is necessary only.
    return dict(common_side_possible=bool((margin > 0.).any()),
                outside_mm=margin.tolist())


def face8(frames, cam):
    """Demand independent starts as well as evidence in the endpoint exposure."""
    items = []
    for f in frames:
        meta = m.describe(f)
        face, reason = tracking.fit(m.planes(f), cam, meta["hw"])
        items.append(face)
    fits = [a for a in items if a]
    need(len(fits) >= 5, "insufficient_views")
    best = max(fits, key=lambda x: sum(tracking.agree(x, y) for y in fits))
    accepted = [v for v in items[:-1] if tracking.agree(best, v)]
    need(len(accepted) >= 5, "unstable_edges")
    last = items[-1]
    if not tracking.agree(best, last):
        f = frames[-1]
        last = tracking.refit(m.planes(f), cam, best, m.describe(f)["hw"])
        need(tracking.agree(best, last), "last_unsupported")
    accepted.append(last)
    sizes = np.asarray([a["observed"] for a in accepted])
    typical = np.median(sizes, axis=0)
    need(np.max(np.ptp(sizes, axis=0)/typical) < .035, "unstable_edges")
    record = dict(observed_median_mm=typical.tolist(), span_mm=np.ptp(sizes, axis=0).tolist(),
                  votes=len(accepted), plane=last, visibility=visibility(last, cam),
                  view=observability.view(last, cam))
    return record, accepted


def reconstruct(raw, cam, ref=(), *, fast=True):
    from ..joint import inference
    from ..optics import native, bootstrap
    from ..quality import static_review, solid_evidence, visibility as sight
    start = time.perf_counter()
    accelerated = bool(not ref and fast and native.connect())
    if accelerated:
        try:
            discovery = bootstrap.initialize(raw, cam)
            result = discovery.result
        except m.NUMERIC as exc:
            reason = str(exc)[:72]
            return None, dict(route="review", accelerated=True, used_reference=False,
                              combined=reason, floor=reason, adjusted=False,
                              elapsed_ms=(time.perf_counter()-start)*1000.)
        result["walls"] = dict(reason="no_reference")
    else:
        result = inference.run(raw, cam, ref)
    # Optional background changes the seed and has a different measured error profile.
    box = result["combined" if ref else "unassisted"]
    status = {k: result[k].get("reason", "ok") for k in ("floor", "top", "walls", "facets")}
    status.update(accelerated=accelerated, used_reference=bool(ref and box.get("method") == "walls"),
                  route="joint" if ref else "review", combined=box.get("reason","ok"),
                  elapsed_ms=result["ms"], adjusted=box.get("adjusted", False))
    if ref:
        from ..quality import floor_mark
        status["ground"] = floor_mark.observe(raw, cam, ref, result["floor"])
        status["elapsed_ms"] = (time.perf_counter()-start)*1000.
    if "dims" not in box:
        return None, status
    try:
        if accelerated:
            eyes, observed = discovery.evidence.eyes, discovery.evidence.observed
        else:
            eyes, observed = solid_evidence.observations(raw)
        status["perimeter"] = solid_evidence.check(box, cam, eyes, observed)
        if ref:
            sight.check(raw, cam, box)
        else:
            from ..quality import contact_check
            initial = box
            box = static_review.solve(raw, cam, result["floor"], initial)
            solid_evidence.outside(box, cam, observed)
            status.update(boundary=box["review"], adjusted=box["review"]["applied"])
            # Never let an alternative contact solve replace the evaluated six-plane output.
            other, detail = contact_check.check(raw, cam, result["floor"], initial, box)
            if detail["applied"]:
                try:
                    solid_evidence.outside(other, cam, observed)
                    checked = m.geometry(other["dims"], other["corners"], cam, other["xyz"])
                except m.NUMERIC as exc:
                    detail = dict(kind=detail["kind"], applied=False, reason=str(exc)[:72])
                else:
                    detail["model"] = dict(checked, method=other["method"])
            status["contact"] = detail
    except m.NUMERIC as exc:
        status.update(combined=str(exc)[:72], visibility="not_confirmed")
        return None, status
    finally:
        status.update(elapsed_ms=(time.perf_counter()-start)*1000.)
    status.update(visibility="checked")
    # Recheck the unit convention, corners and projections before serialization.
    shape = m.geometry(box["dims"], box["corners"], cam, box["xyz"])
    return dict(shape, method=box["method"], dual_support=box.get("dual_support", False),
                adjusted=status["adjusted"]), status


@dataclass
class Timed:
    value: object
    until: float

    def active(self):
        return self.value if time.perf_counter() < self.until else None


class Inspection:
    """No unbounded queues. A retained report always keeps its original exposure."""
    modes = ("measure", "reference", "first", "adjacent", "clear")

    def __init__(self, stream):
        self.stream = stream
        self.guard = threading.RLock()
        self.first = self.reference = self.report = Timed(None, 0.)
        self.job = None
        self.series = None
        self.state = dict(phase="idle")
        self.counts = Counter()
        self.closed = False

    def status(self):
        with self.guard:
            if self.series and self.series.until <= time.perf_counter():
                self.series = None
            if not self.report.active():
                self.report = Timed(None, 0.)
            if not self.first.active():
                self.first = Timed(None, 0.)
            if not self.reference.active():
                self.reference = Timed(None, 0.)
            return dict(self.state, has_report=bool(self.report.active()),
                        has_first=bool(self.first.active()), has_ref=bool(self.reference.active()),
                        counts=dict(self.counts))

    def read(self, request_id):
        with self.guard:
            value = self.report.active()
            if not value or value[0]["request"] != request_id:
                return dict(error="expired_report"), None
            return value

    def keep(self, request, token, *, view_axis=None):
        # Only use a report made here. Do not accept geometry from the browser.
        from .repeated import Series
        with self.guard:
            record = self.report.active()
            need(not self.closed and record and self.state["phase"] == "ready" and
                 record[0]["request"] == request, "expired_report")
            now = time.perf_counter()
            gen, ring, _, _ = self.stream.rx.read(now)
            need(ring and not self.stream.rx.closed and not self.stream.fault and
                 -.002 <= now-ring[-1]["seconds"] < .25, "missing_frames")
            result = record[0]
            newest = m.identity(ring[-1])
            need(all(newest[k] == result["frame"][k] for k in ("epoch","cal","generation")) and
                 (newest["id"]-result["frame"]["id"])&0xffffffff < 1<<31, "different_profile")
            if view_axis is not None:
                need(self.series and self.series.target and len(self.series.visits)==1
                     and token==self.series.token, "view_axis_requires_second")
            updated, receipt = Series.add(self.series, token, result, gen, now)
            if view_axis and self.series and len(updated.visits)==2:
                from ..v20.aimed.priority import refocus
                updated,receipt=refocus(updated,receipt,result["cam"],self.series.target,
                                        view_axis,printed=False)
            d.encode(receipt)
            self.series = updated
            return receipt

    def close(self):
        with self.guard:
            self.series = None
            self.closed = True
            j = self.job
        if j:
            j.join(15.)
        with self.guard:
            self.first = self.reference = self.report = Timed(None, 0.)

    def start(self, mode, token=None):
        with self.guard:
            need(not self.closed and mode in self.modes, "invalid_command")
            need(self.state["phase"] != "running", "busy")
            if mode == "clear":
                self.series = None
                self.first = self.reference = self.report = Timed(None, 0.)
                self.state = dict(phase="idle")
                return self.status()
            if mode == "adjacent":
                first = self.first.active()
                need(first and isinstance(token, str) and token.isascii() and
                     secrets.compare_digest(token, first["token"]), "expired_front")
            now = time.perf_counter()
            gen, ring, _, _ = self.stream.rx.read(now)
            need(len(ring) == 8 and not self.stream.rx.closed and not self.stream.fault and
                 -.002 <= now-ring[-1]["seconds"] < .16, "missing_frames")
            if mode == "first":
                self.first = Timed(None, 0.)
            if mode in ("reference", "first", "adjacent"):
                self.series = None
            if mode == "reference":
                self.reference = Timed(None, 0.)
            self.report = Timed(None, 0.)
            request = secrets.token_hex(12)
            self.state = dict(phase="running", mode=mode, request=request, exposure=ring[-1]["frame_id"])
            self.job = threading.Thread(target=self._work, args=(mode, gen, ring, request),
                                        name="inspection", daemon=True)
            self.job.start()
            return self.status()

    def _work(self, mode, gen, ring, request):
        begin = time.perf_counter()
        try:
            result, first, ref = self._evaluate(mode, gen, ring, request)
            result["elapsed_ms"] = (time.perf_counter()-begin)*1000.
            d.encode(result)
            with self.guard:
                if self.closed:
                    return
                if first:
                    self.first = Timed(first, time.perf_counter()+180.)
                if mode == "adjacent":
                    self.first = Timed(None, 0.)
                if ref:
                    self.reference = Timed(ref, time.perf_counter()+600.)
                self.report = Timed((result, ring[-1]["raw"]), time.perf_counter()+180.)
                self.state = dict(self.state, phase="ready", outcome=result["outcome"],
                                  elapsed_ms=result["elapsed_ms"])
                self.counts[result["outcome"]] += 1
        except Exception as exc:
            if not isinstance(exc, m.NUMERIC):
                import traceback
                traceback.print_exc()
            code = str(exc)[:80] if isinstance(exc, ValueError) else "inspection_error"
            with self.guard:
                self.counts["rejected"] += 1
                self.state = dict(self.state, phase="rejected", reason=code)

    def _evaluate(self, mode, gen, frames, request):
        geom = self.stream.geom
        raw, motion = frames8(frames, geom)
        cam = m.camera(geom)
        last = frames[-1]
        meta = d.info(geom, last, 0., 0., {}, time.perf_counter())
        result = dict(meta, origin="inspection", live=False, request=request, mode=mode,
                      frames=[m.identity(f) for f in frames], motion=motion, box=None, rx_generation=gen,
                      face=None, outcome="rejected")
        first = ref = None
        if mode == "reference":
            blank = field_solve.Background(raw, cam)
            ref = ground_link.Reference.record(blank, last, gen)
            result.update(outcome="reference", support=blank.old)
        elif mode in ("first", "adjacent"):
            face, points = face8(frames, cam)
            pose = turn.stable(points, m.identity(last), cam)
            turn.interval(pose, cam)
            result["face"] = face
            if mode == "first":
                first = dict(pose=pose, gen=gen, token=secrets.token_hex(12))
                result.update(outcome="first", token=first["token"])
            else:
                start = self.first.active()
                need(start, "expired_front")
                capture_scope.validate(start["pose"]["frame"], pose["frame"], start["gen"], gen)
                model = turn.pair(start["pose"], pose, cam, same_upright_adjacent=True)
                result.update(outcome="two_poses", box=dict(model["box"], method="two_poses"),
                              pair={k: model[k] for k in ("common_heights_mm", "base_difference_mm",
                                                          "observations", "corrections_mm")})
        else:
            held = self.reference.active()
            refs, warning = [], None
            if held:
                try:
                    refs.append(held.checked(last, gen, cam))
                except ValueError as exc:
                    warning = ground_link.reason(str(exc))
                    if str(exc) != "reference_overlap":
                        with self.guard:
                            self.reference = Timed(None, 0.)
            box, detail = reconstruct(raw, cam, refs)
            check = detail.pop("ground", warning)
            if check is not None:
                result["ground"] = ground_link.attach(check, last)
            contact = detail.pop("contact", None)
            result.update(box=box, evidence=detail, boundary=detail.get("boundary"), contact=contact)
            if box is not None:
                result["outcome"] = "solid"
            else:
                try:
                    face, _ = face8(frames, cam)
                    result.update(face=face, outcome="surface")
                except m.NUMERIC as exc:
                    result["evidence"]["face"] = str(exc)[:80]
        return result, first, ref
