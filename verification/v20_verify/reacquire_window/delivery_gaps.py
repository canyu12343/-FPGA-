"""Reconcile the actual worst browser window against the same hardware IDs.

Scalar-only. No device, library, capture, profile or scoring changes. For a
new run use a previously adjudicated local sustained report, never a free path.
"""
from argparse import ArgumentParser
from bisect import bisect_left
from collections import Counter
from heapq import merge
from itertools import groupby
import json
from math import isfinite
import re

if __package__:
    from . import paint_budget as budget
else:
    import paint_budget as budget

MASK, ordered, require = budget.MASK, budget.ordered, budget.require

NS = 1_000_000_000
WIDTH = 10*NS
ROOT = budget.ROOT/".sim_out/v19"


def sweep(ticks, span, width=WIDTH):
    """Exact integer-nanosecond [start,start+width) membership and start ranges.

    Enter at frame-width+1 and leave at frame+1. Apply ties atomically.
    No fixed bins and no reconstruction from the scorer's rounded offset.
    """
    require(0 < width <= span and ticks and ticks[0] >= 0 and ticks[-1] < span
            and all(type(t) is int for t in ticks)
            and all(x <= y for x, y in zip(ticks, ticks[1:])), "invalid_browser_times")
    reach = span-width
    hits = bisect_left(ticks, width)
    enter = ((t-width+1, 1) for t in ticks if width <= t < span)
    leave = ((t+1, -1) for t in ticks if t < reach)
    intervals = merge(enter, leave, ((reach+1, 0),))
    low, start, span_low, last = len(ticks)+1, None, 0, 0
    below = {limit: [0, None, None] for limit in (400, 401)}
    for end, changes in groupby(intervals, lambda row: row[0]):
        if hits < low:
            low, start, span_low = hits, last, 0
        if hits == low:
            span_low += end-last
        for limit, row in below.items():
            if hits < limit:
                row[0] += end-last
                if row[1] is None:
                    row[1] = last
                row[2] = end-1
        hits += sum(delta for _, delta in changes)
        last = end
    require(bisect_left(ticks, start+width)-bisect_left(ticks, start) == low,
            "window_membership")
    return dict(count=low, start_ns=start, end_ns=start+width, minimum_start_ticks=span_low,
                below={n: dict(start_ticks=r[0], first_ns=r[1], last_ns=r[2])
                       for n, r in below.items()})


def align(view, trace):
    """Same best-RTT anchors and jitter allowance as verify_chain.score."""
    def point(rows):
        require(len(rows) >= 4 and all(k == trace["begin"] and a <= b and
                all(isfinite(x) for x in (a, b, q)) for a, b, q, k in rows), "clock_session")
        a, b, q, _ = min(rows, key=lambda r: r[1]-r[0])
        return .0005*(a+b), q, .0005*(b-a)
    u, p, e = point(view["before"])
    v, q, f = point(view["after"])
    require(u < v and p < q and max(e, f) < .02 and abs(q-p-v+u) < .05, "clock_order")

    def host(ms):
        return p+(q-p)*((view["start"]+ms)/1000.-u)/(v-u)
    require(trace["begin"] <= host(0) < host(view["duration"]) <= trace["end"], "clock_limits")
    return host, max(e, f)+.00035


def _offsets(ids, origin):
    return [(i-origin) & MASK for i in ids]


def ledger(rx, pc, paint, current_rx, current_pc, current_paint):
    """Three aligned cohorts. A crossing is neither a missed nor an invented ID."""
    for ids in (rx, pc, paint, current_rx, current_pc, current_paint):
        ordered(ids)
    need_rx, need_pc, need_draw = set(rx), set(pc), set(paint)
    require(need_draw <= need_pc <= need_rx, "stage_membership")
    for rows, all_rows in ((current_rx, rx), (current_pc, pc), (current_paint, paint)):
        left = all_rows.index(rows[0])
        require(all_rows[left:left+len(rows)] == rows, "bad_window_slice")
    first, last = current_rx[0], current_rx[-1]
    count = ((last-first) & MASK)+1
    skipped = [(first+j) & MASK for j in range(count) if ((first+j) & MASK) not in need_rx]

    def moves(earlier, later, entire):
        lhs, rhs = set(earlier), set(later)
        missed, outside, delayed = [], [], []
        for k in earlier:
            if k in rhs:
                continue
            if k in entire:
                delayed.append(k)
            elif entire is need_draw and ((k-paint[0]) & MASK) > ((paint[-1]-paint[0]) & MASK):
                # At the ends of the whole trial a delivered frame might be
                # outside all observation. Do not label it 'skipped render'.
                outside.append(k)
            else:
                missed.append(k)
        carried = [k for k in later if k not in lhs]
        require(len(earlier)-len(missed)-len(outside)-len(delayed)+len(carried) == len(later),
                "nonconserving_transfer")
        return dict(lost=missed, unobserved_edge=outside, out=delayed, into=carried)
    a = moves(current_rx, current_pc, need_pc)
    b = moves(current_pc, current_paint, need_draw)
    shift = sum(len(g["into"])-len(g["out"]) for g in (a,b))
    require(count == len(current_rx)+len(skipped) and
            count-len(skipped)-len(a["lost"])-len(b["lost"])-len(b["unobserved_edge"])+shift
            == len(current_paint), "window_balance")
    return dict(rx_span=[first, last], numbered=count, no_rx=skipped, received=len(current_rx),
                analysis=a, analysed=len(current_pc), presentation=b, drawn=len(current_paint),
                net_crossing=shift, first_last_draw=[current_paint[0], current_paint[-1]])


def host_slice(rows, start, stop, eps):
    times = [row[0] for row in rows]
    require(all(isfinite(t) for t in times) and
            all(a <= b for a, b in zip(times, times[1:])), "host_order")
    def section(left, right):
        return bisect_left(times, left), bisect_left(times, right)
    lo, hi = section(start, stop)
    inside = section(start+eps, stop-eps)
    outside = section(start-eps, stop+eps)
    return [r[1] for r in rows[lo:hi]], dict(
        count_bounds=[inside[1]-inside[0], outside[1]-outside[0]],
        uncertain_edges=[r[1] for r in rows[outside[0]:inside[0]]+rows[inside[1]:outside[1]]])


def interior(ids, times, rx, pc):
    """A second, ID-only accounting. It cannot see a skip beyond the last draw."""
    ordered(ids)
    holes = [i for i in range(1,len(ids)) if ((ids[i]-ids[i-1]) & MASK) != 1]
    totals = Counter()
    for j in holes:
        for offset in range(1,(ids[j]-ids[j-1]) & MASK):
            i = (ids[j-1]+offset) & MASK
            totals["no_rx" if i not in rx else "no_analysis" if i not in pc else "no_draw"] += 1
    span = ((ids[-1]-ids[0]) & MASK)+1
    require(span == len(ids)+sum(totals.values()), "id_span_balance")
    result = dict(span=span, drawn=len(ids), gaps=dict(totals))
    if holes:
        begin, end = holes[0]-1, holes[-1]
        result.update(bracketing_draws=[ids[begin],ids[end]],
                      bracketing_seconds=[round(times[i]/1000.,7) for i in (begin,end)])
    return result

def counters(rows, start, stop, eps):
    """Use only counter increments bracketed by complete polling intervals."""
    size = len(rows[0]) if rows else 0
    require(size in (6, 8) and all(len(r)==size and isfinite(r[0]) and isfinite(r[1])
            and r[0] <= r[1] and all(type(v) is int and v >= 0 for v in r[2:6])
            and (size == 6 or (0 <= r[6] <= 100 and type(r[7]) is int and r[7] >= 0))
            for r in rows), "counter_columns")
    require(all(a[1] <= b[0] and all(x<=y for x,y in zip(a[2:6],b[2:6]))
                for a,b in zip(rows,rows[1:])), "counter_reset")
    core = [r for r in rows if r[0] >= start+eps and r[1] < stop-eps]
    require(len(core) >= 2, "insufficient_counter_coverage")
    def ms(t):
        return round((t-start)*1000., 3)
    intervals = [[ms(a[0]), ms(b[1]), b[4]-a[4]] for a,b in zip(core, core[1:]) if b[4] > a[4]]
    edge = sum(b[4]-a[4] for a,b in zip(rows, rows[1:]) if a[0] < stop+eps and b[1] >= start-eps)
    inner = core[-1][4]-core[0][4]
    return dict(samples=len(core), stable_core_ms=[ms(core[0][1]), ms(core[-1][0])],
                driver_discards=inner, errors=core[-1][5]-core[0][5],
                possible_edge_discards=edge-inner, positive_intervals_ms=intervals,
                minimum_available_mib=min(r[7] for r in core)//1048576 if size==8 else None)


def detail(view, stamps, times, host, eps, lo, hi, missed, models, decisions):
    """Relate analysis marks to the surrounding distinct observations only."""
    ids, client = view["ids"], view.get("client")
    if client:
        require(len(client)==len(ids) and all(len(r)==5 and
                all(type(t) in (int,float) and isfinite(t) and t >= -.01 for t in r)
                for r in client), "client_fields")
    offsets = _offsets(ids, ids[0])
    def pair(k):
        left, right = ids[k-1], ids[k]
        a,b = view["times"][k-1:k+1]
        elapsed = (host(b)-host(a))*1000.
        analysis = (times[right]-times[left])*1000.
        rx = 1000.*(stamps[right][0]-stamps[left][0])
        return dict(ids=[left,right], browser_s=[round(a/1000.,7), round(b/1000.,7)],
                    gap_ms=round(b-a,3), rx_delta_ms=round(rx,3),
                    analysed_delta_ms=round(analysis,3),
                    change_after_analysis_ms=round(elapsed-analysis,3),
                    next_client_ms=[round(t,3) for t in client[k]] if client else None)
    around = {}
    for i in missed:
        k = bisect_left(offsets, (i-ids[0]) & MASK)
        require(0 < k < len(ids) and i != ids[k], "unbracketed_omission")
        delta = times[i]-host(view["times"][k-1])
        status = ("before" if delta < -eps else "after" if delta > eps else "uncertain")
        around.setdefault(k, []).append((i, status))
    groups = [dict(pair(k), skipped=rows) for k, rows in around.items()]
    worst = max(range(lo+1,hi), key=lambda k:view["times"][k]-view["times"][k-1],
                default=None)
    def reason(i):
        state, tag = decisions[i]
        return state+"/"+tag if state in ("lost","checking","unavailable") else state
    def reasons(rows):
        return dict(Counter(reason(i) for i in rows)) if decisions is not None else None
    visible = ids[lo:hi]
    missing = [i for i in visible if i not in models]
    return dict(analysed_relative_to_previous_draw=dict(Counter(v for r in around.values() for _,v in r)),
                unpainted_cuboids=sum(i in models for i in missed), omission_groups=groups,
                decision_unpainted=reasons(missed), decision_drawn_without_model=reasons(missing),
                drawn_without_model=len(missing), drawn_models=len(visible)-len(missing),
                max_internal_pair=pair(worst) if worst is not None else None,
                left_pair=pair(lo) if lo else None, right_pair=pair(hi) if hi<len(ids) else None)


def _chain(name, sustained):
    if name in budget.SEALS:
        require(sustained is None, "redundant_adjudication")
        suffix, sig = budget.SEALS[name]
        return budget.read(ROOT/f"chain_20261230_{suffix}.json", sig)
    # Future trials are read only after sustain_check produced a sealed
    # adjudication. Its numerical/driver imports are not needed here.
    require(re.fullmatch(r"chain_\d{8}_\d{6}_\d{6}\.json", name) and
            re.fullmatch(r"sustained_\d{8}_\d{6}_\d{6}\.json", sustained or ""), "unverified_name")
    report = ROOT/sustained
    side = report.with_suffix(".sha256")
    require(side.resolve(strict=True) == side and side.stat().st_size < 100, "bad_digest_path")
    rows = budget.read(report, side.read_text("ascii").strip())["rows"]
    matches = [r for r in rows if r["name"]==name]
    require(len(matches)==1, "not_adjudicated")
    row, = matches
    data = budget.read(ROOT/name, row["source"])
    stage = data["measured"][0]["stages"]["browser"]
    require(all(data[k]==row[k] for k in ("station","browser")) and
            row["new_frames"] == stage["count"] and
            row["cadence"]["browser"]["ten"]["floor"] == stage["min_count"], "different_adjudication")
    return data


def telemetry(c, kind):
    filename = c[kind]
    require(re.fullmatch(kind+r"_\d{8}_\d{6}_\d{6}\.json", filename), "bad_counter_name")
    info = budget.read(ROOT/filename, c[kind+"_sha"])
    require(all(c[key] == info[key] for key in ("station", "browser", "start")) and
            info["images" if kind=="panel" else "image_data"] is False, "counter_source")
    return info

def assess(name, sustained=None):
    c = _chain(name, sustained)
    require(re.fullmatch(r"contest_\d{8}_\d{6}_\d{6}", c["station"]) and
            re.fullmatch(r"browser_\d{17}\.json", c["browser"]), "bad_session")
    station = budget.ROOT/"board_test_kit/results_v11"/c["station"]
    summary = budget.read(station/"summary.json", c["station_proof"])
    browser = budget.read(ROOT/c["browser"], c["source"])
    require(len(browser["views"]) == len(c["measured"]) == 1 and
            browser["mode"]=="isolated-headless-animation-frame" and not browser["images"] and
            not browser["scriptErrors"] and not summary["stored_images"] and not summary["failure"],
            "wrong_session")
    v = browser["views"][0]["trace"]
    ref = c["measured"][0]
    stages = ref["stages"]
    ids = v["ids"]
    require(v["view"]=="depth-xyz" and not v["mismatched"] and not v["errors"] and
            len(ids)==len(v["times"])==len(v["keys"]) and v["stale"]>=0, "invalid_view")
    cloud = v.pop("cloud")
    require(all(k == i and type(n) is int and 0 <= n <= support
                for (k,n,support),i in zip(cloud["draws"],ids,strict=True))
            and sum(n>0 for _,n,_ in cloud["draws"])==stages["browser_cloud"]["count"],
            "cloud_frame")
    del cloud
    v.pop("spatial", None)
    ticks = [round(t/1000.*NS) for t in v["times"]]
    focus = sweep(ticks, round(v["duration"]/1000.*NS))
    require(focus["count"] == stages["browser"]["min_count"] and
            len(ids) == stages["browser"]["count"], "different_minimum")
    lo, hi = (bisect_left(ticks, focus[k]) for k in ("start_ns", "end_ns"))
    tr = budget.read(station/"trace.json", summary["trace"])
    tr.pop("xyz_identity", None)
    require(len(tr["rx"]) == summary["totals"]["received"] == summary["complete"]
            and len(tr["analysed"])==summary["totals"]["analysed"]
            and len(tr["cuboid"])==summary["totals"].get("solids", 0), "trace_totals")
    host, eps = align(v, tr)
    require(round(eps*1000.,4)==ref["anchor_uncertainty_ms"], "clock_budget")
    a, b = host(focus["start_ns"]/1.e6), host(focus["end_ns"]/1.e6)
    rx = [r[1] for r in tr["rx"]]
    pc = [r[1] for r in tr["analysed"]]
    events, waiting = budget.analyse(ids, v["models"], rx, pc)
    del waiting
    for k, key in (("no_rx","missing_before_accept"),("no_analysis","skipped_analysis"),
                   ("no_paint","skipped_render")):
        require(events[k] == ref["exposure_flow"][key], "different_flow")
    stamps = {r[1]:r for r in tr["rx"]}
    times = {k:t for t,k in tr["analysed"]}
    models = {k for _,k in tr["cuboid"]}
    require(len(models)==len(tr["cuboid"]) and all(times.get(k)==t for t,k in tr["cuboid"])
            and v["models"]==[k for k in ids if k in models], "model_identity")
    for i, key, ms in zip(ids,v["keys"],v["times"],strict=True):
        when, _, tick, crc, _, _ = stamps[i]
        require(key==f"{i:08x}-{tick:016x}-{crc:08x}" and when<=times[i]<=host(ms)+eps,
                "different_exposure")
    visible = ids[lo:hi]
    arrived, rx_edge = host_slice(tr["rx"], a, b, eps)
    completed, pc_edge = host_slice(tr["analysed"], a, b, eps)
    book = ledger(rx, pc, ids, arrived, completed, visible)
    decision = budget.verified(tr)
    timing = detail(v, stamps, times, host, eps, lo, hi, book["presentation"]["lost"], models, decision)
    timing["start_to_first_ms"] = round(v["times"][lo]-focus["start_ns"]/1.e6,3)
    timing["last_to_end_ms"] = round(focus["end_ns"]/1.e6-v["times"][hi-1],3)
    info = dict(session=c["station"], minimum=focus, balance=book, timing=timing,
                interior=interior(visible, v["times"][lo:hi], stamps, times),
                boundary=dict(uncertainty_ms=round(1000.*eps,4), rx=rx_edge, analysed=pc_edge),
                global_only=dict(stale_callbacks=v["stale"], decoded=v["decoded"], draws=v["draws"],
                                 observed=len(ids), new_decisions=decision is not None))
    if v.get("transport"):
        before, after = (v["transport"][k] for k in ("begin","end"))
        names = ("requests", "headers", "bodies", "resets", "cancelled", "failed",
                 "headerTimeouts", "bodyTimeouts", "withdrawn", "discarded")
        info["global_only"]["transport"] = {k:after[k]-before[k] for k in names if k in before and k in after}
    # Bin only events with their own timestamp. Missing IDs have none.
    info["seconds"] = []
    for k in range(10):
        p = focus["start_ns"]+k*NS
        left, right = host(p/1.e6), host((p+NS)/1.e6)
        sub = dict(draws=bisect_left(ticks,p+NS)-bisect_left(ticks,p))
        for key, group in (("received",arrived), ("analysed",completed)):
            event = (lambda i: stamps[i][0]) if key=="received" else times.__getitem__
            rows = [i for i in group if left <= event(i) < right]
            sub[key] = len(rows)
            if key=="analysed":
                sub["never_drawn"] = sum(i in book["presentation"]["lost"] for i in rows)
        info["seconds"].append(sub)
    require(all(sum(r[k] for r in info["seconds"])==v for k,v in
                (("received",len(arrived)),("analysed",len(completed)),("draws",len(visible)),
                 ("never_drawn",len(book["presentation"]["lost"])))), "subwindow_balance")
    del times, stamps, tr, decision, models
    if c.get("wire"):
        wire = telemetry(c, "wire")["samples"]
        info["nic"] = counters(wire, a, b, eps)
        del wire
    if c.get("panel"):
        item = telemetry(c, "panel")
        witnessed = set(item["c1"]) & set(item["d1"])
        require(len(witnessed)==ref["panel"]["c1_d1"], "panel_ids")
        info["uart"] = dict(both_missing_rx=[i for i in book["no_rx"] if i in witnessed],
                            internal_ok=ref["panel"]["internal_ok"], issues=ref["panel"]["issues"])
    return info


if __name__ == "__main__":
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("name", help="minute, long, parallel, or a previously adjudicated chain basename")
    parser.add_argument("--sustained", help="sealed sustained basename for a new chain")
    args = parser.parse_args()
    print(json.dumps(assess(args.name, args.sustained), sort_keys=True, allow_nan=False))
