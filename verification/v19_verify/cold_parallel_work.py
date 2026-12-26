"""Experiment only. Isolate two proposal caches without changing their solvers."""
from concurrent.futures import CancelledError, wait
from copy import copy
from dataclasses import dataclass
from threading import get_ident
from time import perf_counter_ns as clock, thread_time_ns as cpu

from cold_compare import active, compare, np
from geometry_v11 import burst, measure, panels
from geometry_v11.field_lab import solve
from geometry_v11.joint import current, inference
from geometry_v11.optics import bootstrap, native, support
from geometry_v11.panels import need
from geometry_v11.quality import solid_evidence, visibility
from geometry_v11.v19 import acquire, cold_seed, track_seed


def check(condition, reason):
    # A failed experimental invariant is never a production numeric rejection.
    if not condition:
        raise AssertionError(reason)


def checkpoint(stop):
    if stop.is_set():
        raise CancelledError()


def branch(fn, stop):
    checkpoint(stop)
    start, cost, ticks = clock(), cpu(), active()
    out = fn()
    end = clock()
    return out, (start, end, cpu()-cost, active()-ticks, get_ident())


def dual(pool, stop, left, right, profile, key):
    """At most one submitted future. Drain it even if the first branch fails."""
    checkpoint(stop)
    before = clock()
    task = pool.submit(branch, right, stop)
    try:
        first, a = branch(left, stop)
    except BaseException:
        if not task.cancel():
            wait((task,))
        raise
    second, b = task.result()
    elapsed = clock()-before
    checkpoint(stop)
    check(a[4] != b[4], "branches unexpectedly on one thread")
    overlap = max(0, min(a[1], b[1])-max(a[0], b[0]))
    profile[key] = dict(wall_ms=elapsed/1e6, overlap_ms=overlap/1e6,
                        left_ms=(a[1]-a[0])/1e6, right_ms=(b[1]-b[0])/1e6,
                        sum_cpu_ms=(a[2]+b[2])/1e6, extra_cpu_ms=b[2]/1e6,
                        extra_ticks=b[3])
    return first, second


def readonly(a):
    out = a.view()
    out.flags.writeable = False
    return out


@dataclass(frozen=True)
class Inputs:
    eyes: tuple
    observed: tuple
    med: object
    pairs: object
    pool: object
    items: tuple

    @classmethod
    def of(cls, ev):
        return cls(tuple(map(readonly, ev.eyes)), tuple(map(readonly, ev.observed)),
                   readonly(ev.med), readonly(ev.pairs), readonly(ev.pool),
                   tuple(map(readonly, ev.items)))


def isolated(chart, ev):
    local = copy(chart)
    local.cam = dict(chart.cam)
    local.n, local.u, local.t = (readonly(v.copy()) for v in (chart.n, chart.u, chart.t))
    local.scan = [readonly(v.copy()) for v in chart.scan]
    nominee = cold_seed.prepare(local, ev.eyes)
    check(type(nominee) is cold_seed.Nomination, "wrong accelerated chart")
    return nominee


def top(nominee, ev):
    probes, _ = cold_seed.probes(nominee)
    return solve.shot(lambda: bootstrap.lid(nominee, ev, probes=probes))


def walls(nominee, ev, frames):
    _, probes = cold_seed.probes(nominee)
    return solve.shot(lambda: track_seed.pairs(nominee, ev, frames, probes=probes))


def serial_pair(chart, ev, frames):
    nominee = cold_seed.prepare(chart, ev.eyes)
    check(type(nominee) is cold_seed.Nomination, "missing serial accelerator")
    return top(nominee, ev), walls(nominee, ev, frames)


def parallel_floor(ev, cam, motion, helper, stop, metrics):
    """Same dense slots and merge order as support.fit, two independent RNGs."""
    need(0. <= motion <= 1., "moved_surface")

    def halves():
        first = support.dense(ev, 1, dict(cam))[0]
        checkpoint(stop)
        return [first, support.dense(ev, 2, dict(cam))[0]]

    (plane, description), others = dual(
        helper, stop, lambda: support.dense(ev, 0, dict(cam)), halves, metrics, "floor")
    xy = np.array([[x, y] for x in (0., 639.) for y in (240., 479.)])
    rays = panels.rays(xy, cam)
    spread = [float(np.max(abs(rays@(p-plane)))) for p in others]
    need(max(spread) <= max(.50, 3.*description["sigma_px"]), "inconsistent_floor")
    chart = native.Chart((description["normal"], description["height_mm"]), cam)
    return chart, dict(description, split_error_px=spread, motion=float(motion))


def experimental(frames, cam, trace, helper, stop, variant, metrics, audit):
    """The E97 measured-floor, upright, temporal-guard, noncompact path only."""
    need(len(frames) == 8 and all(not f.flags.writeable and f.dtype == acquire.DTYPE and
         f.shape == (480, 640) for f in frames), "read_only_burst")
    before = clock()
    moving = burst.check([(f["raw_left"].copy(), f["raw_right"].copy()) for f in frames])
    trace["motion"] = float(moving)
    if moving > 1.:
        need(False, "moved_surface")
    ev = native.Evidence(frames)
    frozen = Inputs.of(ev)
    trace["evidence_ms"] = (clock()-before)/1e6
    checkpoint(stop)
    try:
        if variant in ("floor", "both"):
            chart, plane = parallel_floor(frozen, cam, moving, helper, stop, metrics)
        else:
            chart, plane = support.fit(frozen, cam, moving)
    except measure.NUMERIC as exc:
        # No such case in this authorized roll. Do not silently count the
        # production alternative floor path as a successful parallel test.
        check(str(exc) not in acquire.NO_FLOOR, "requires independent planes path")
        raise
    trace.update(floor=plane, floor_observed=True)
    trace["floor_ms"] = (clock()-before)/1e6-trace["evidence_ms"]
    trace["setup_ms"] = (clock()-before)/1e6
    trace["source"] = "measured_floor"
    checkpoint(stop)
    if variant in ("search", "both"):
        lid, sides = dual(helper, stop,
                          lambda: top(isolated(chart, frozen), frozen),
                          lambda: walls(isolated(chart, frozen), frozen, frames),
                          metrics, "search")
    else:
        lid, sides = serial_pair(chart, ev, frames)
    audit.update(chart=chart, ev=ev, pair=(lid, sides))
    for k, result in (("lid", lid), ("sides", sides)):
        trace[k] = result.get("reason", "ok")
        trace[k+"_ms"] = result["ms"]
    checkpoint(stop)
    proposal = inference.select(solve.combine(dict(reason="no_reference"), lid), sides)
    need("dims" in proposal, proposal.get("reason", "missing_views"))
    start = clock()
    engine = current.Refit(chart, ev.eyes, *ev.observed, proposal)
    acquire.half_check(trace, ev, engine)
    visibility.check(frames, cam, proposal)
    solid_evidence.check(proposal, cam, ev.eyes, ev.observed, refit=engine)
    trace["confirm_ms"] = (clock()-start)/1e6
    trace["ms"] = (clock()-before)/1e6
    return acquire.Initial(chart, ev, proposal, engine, trace)


def run(frames, cam, helper, stop, variant):
    start, cost, ticks = clock(), cpu(), active()
    trace, metrics, audit = {}, {}, {}
    result = dict(trace=trace)
    checkpoint(stop)
    try:
        if variant == "serial":
            state = acquire.cold(frames, cam, trace=trace, uprights=True, temporal_guard=True)
        else:
            state = experimental(frames, cam, trace, helper, stop, variant, metrics, audit)
        result["seed"] = state.proposal
        checkpoint(stop)
        reviewed = acquire.reviewed(state, frames, "refine")
        result["reviewed"] = reviewed.proposal
        checkpoint(stop)
        confirm = acquire.Confirm(reviewed, frames[-1], None)
        result.update(provenance=confirm.provenance, decision="ok")
    except measure.NUMERIC as exc:
        result["decision"] = str(exc)
    checkpoint(stop)
    end = clock()
    active_ticks = active()-ticks+sum(v["extra_ticks"] for v in metrics.values())
    cpu_ms = (cpu()-cost)/1e6+sum(v["extra_cpu_ms"] for v in metrics.values())
    report = dict(total_ms=(end-start)/1e6, cpu_ms=cpu_ms, mcycles=active_ticks/1e6)
    for key in ("setup", "floor", "lid", "sides", "evidence", "confirm", "review"):
        if key+"_ms" in trace:
            report[key+"_ms"] = trace[key+"_ms"]
    if "sides_ms" in trace:
        report["search_ms"] = trace["lid_ms"]+trace["sides_ms"]
    for key, value in metrics.items():
        if key == "search":
            report["search_ms"] = value["wall_ms"]
        for name in ("overlap_ms", "sum_cpu_ms", "wall_ms", "left_ms", "right_ms"):
            report[key+"_"+name] = value[name]
    return result, report, audit, start, end


def verify_pair(audit, frames, cam):
    """After the clock stops, compare even the losing and refused proposals."""
    check(set(audit) == {"chart", "ev", "pair"}, "missing raw proposals")
    original = native.Evidence(frames)
    for key in ("med", "pairs", "pool", "observed", "eyes"):
        compare(getattr(original, key), getattr(audit["ev"], key), "read_only."+key)
    chart = audit["chart"]
    compare(chart.cam, cam, "camera")
    compare(serial_pair(chart, original, frames), audit["pair"], "both_proposals")
