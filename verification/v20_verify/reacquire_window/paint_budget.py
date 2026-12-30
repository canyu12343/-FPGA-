"""Count a painted-but-unmodelled exposure exactly once. No images or labels.

The counterfactual is an engineering bound for the same displayed schedule.
It never assigns a box, changes a record, or returns a substituted time series.
"""
from argparse import ArgumentParser
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path
import re
import sys

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/"software/host_pc/geometry_v11/v19"))
from throughput import window
sys.path.insert(0, str(ROOT/"software/host_pc"))
from geometry_v11.v20.reentry.draw_profile import verified

SEALS = {
    "minute": ("033651_827452", "1007b2a8039dce6de16c2695f41f6b5c51b336f2a197406cf89c9280d49066f2"),
    "long": ("034751_910998", "920aa0355e5403ebd6b723bd1e2f6afdedc43845711b0e20229a1eee99ebd8ca"),
    "parallel": ("044632_312559", "b5703f9d52ca9db6da9068a663a4386d834289f239a57f1e9fd641d4eb7e9e66"),
}
MASK = 2**32-1


def require(condition, name):
    if not condition:
        raise ValueError(name)


def read(path, sig):
    require(path.resolve(strict=True) == path and path.is_relative_to(ROOT) and
            path.stat().st_size < 32*1024**2, "not_a_local_scalar_receipt")
    data = path.read_bytes()
    require(sha256(data).hexdigest() == sig, "receipt_changed")
    return json.loads(data)


def ordered(ids):
    require(bool(ids) and all(type(k) is int and 0 <= k <= MASK for k in ids), "invalid_ids")
    offsets = [(k-ids[0]) & MASK for k in ids]
    require(offsets[-1] < 100000 and all(b > a for a, b in zip(offsets, offsets[1:])),
            "reversed_or_repeated")
    return offsets


def analyse(painted, models, rx, analysed):
    """Return counts and the longest ongoing post-gap index at each affected draw.

    RX-only gap index resets to zero on each missing exposure. No new credit
    at liftoff, in other loss classes, or after the next actually painted box.
    """
    pos = ordered(painted)
    ordered(rx)
    ordered(analysed)
    if models:
        ordered(models)
    accepted, computed = set(rx), set(analysed)
    drawn, full = set(painted), set(models)
    require(full <= drawn <= computed <= accepted, "stage_mismatch")
    require([x for x in painted if x in full] == models, "model_order")
    totals, waiting = Counter(), {}
    outstanding = False
    known = False
    for j in range(pos[-1]+1):
        k = (painted[0]+j) & MASK
        if k not in accepted:
            totals["no_rx"] += 1
            if known:
                if not outstanding:
                    totals["episodes"] += 1
                outstanding = True
                first = j+1
        elif k not in computed:
            totals["no_analysis"] += 1
        elif k not in drawn:
            totals["no_paint"] += 1
        elif k in full:
            known, outstanding = True, False
            totals["solid"] += 1
        elif outstanding:
            waiting[k] = j-first+1
            totals["after_rx_gap"] += 1
        else:
            totals["other"] += 1
    require(len(waiting)+totals["other"]+len(models)==len(painted), "accounting")
    return totals, waiting


def floors(times, length):
    one, ten = (window(times, 0., length, width) for width in (1., 10.))
    return [ten["count"], ten["average_hz"], one["min_count"], ten["min_count"]]


def omissions(tr, ids, full, waiting):
    verified_rows = verified(tr)
    if verified_rows is None:
        return None
    detail = Counter()
    for i in ids:
        if i in full:
            continue
        state, reason = verified_rows[i]
        # A waiting/discovering frame can carry the last failure, not a
        # new occlusion event. Separate the state from its previous cause.
        part = "after_rx_gap" if i in waiting else "other"
        tag = f"{part}/{state}"
        if state in ("lost", "checking", "unavailable"):
            tag += "/"+reason
        detail[tag] += 1
    require(sum(detail.values()) == len(ids)-len(full), "missing_omission")
    return dict(detail)


def assess(name):
    if name in SEALS:
        suffix, signature = SEALS[name]
        filename = f"chain_20261230_{suffix}.json"
    else:
        # New reports first pass through the existing independent verifier.
        # Never accept an arbitrary caller-supplied path or SHA as evidence.
        require(re.fullmatch(r"chain_[0-9]{8}_[0-9]{6}_[0-9]{6}\.json", name), "trial_name")
        sys.path.insert(0, str(ROOT/"verification/v19_verify"))
        import sustain_check
        filename = name
        signature = sustain_check.adjudicate(name)["source"]
    root = ROOT/".sim_out/v19"
    c = read(root/filename, signature)
    require(re.fullmatch(r"contest_[0-9]{8}_[0-9]{6}_[0-9]{6}", c["station"]) and
            re.fullmatch(r"browser_[0-9]{17}\.json", c["browser"]), "station")
    station = ROOT/"board_test_kit/results_v11"/c["station"]
    s = read(station/"summary.json", c["station_proof"])
    tr = read(station/"trace.json", s["trace"])
    browser = read(root/c["browser"], c["source"])
    require(len(browser["views"])==len(c["measured"])==1 and
            browser["mode"]=="isolated-headless-animation-frame" and not browser["images"]
            and not browser["scriptErrors"] and not s["stored_images"] and not s["failure"],
            "wrong_session")
    v = browser["views"][0]["trace"]
    ids, closed = v["ids"], v["models"]
    t = [x*.001 for x in v["times"]]
    duration = .001*v["duration"]
    # present.cjs increments stale and immediately continues, before
    # populating times/ids. Those RAF callbacks never count as new views.
    require(len(t) == len(ids) and v["view"]=="depth-xyz" and v["stale"]>=0
            and not v["errors"] and not v["mismatched"] and
            0 <= t[0] <= t[-1] < duration, "invalid_view")
    stamps = {i:f"{i:08x}-{tick:016x}-{crc:08x}" for _,i,tick,crc,_,_ in tr["rx"]}
    require(v["keys"] == [stamps[i] for i in ids], "different_exposures")
    approved = {r[1] for r in tr["cuboid"]}
    require(closed==[i for i in ids if i in approved], "different_model_keys")
    totals, waiting = analyse(ids, closed, [r[1] for r in tr["rx"]], [r[1] for r in tr["analysed"]])
    closed = set(closed)
    reference = c["measured"][0]
    stages = reference["stages"]
    flow = reference["exposure_flow"]
    for a,b in zip(("no_rx","no_analysis","no_paint"),
                   ("missing_before_accept","skipped_analysis","skipped_render")):
        require(totals[a] == flow[b], "missing_count")
    def bound(min_frames):
        times = [a for i,a in zip(ids,t) if i in closed or
                 (min_frames is not None and waiting.get(i, 0) >= min_frames)]
        return floors(times, duration)
    raw, real = floors(t, duration), bound(None)
    for x,y in (("browser",raw),("browser_cuboid",real),("xyz_cuboid",real)):
        r = stages[x]
        require(not r["repeated"] and not r["reversed"] and
                y[0]==r["count"] and y[1]==r["average_hz"] and y[3]==r["min_count"],
                "score_disagreement")
    # A fresh result can only use allowed *existing* draws. This ideal
    # bound assumes every other geometry, motion and visibility check passes.
    ceiling = {k:bound(k) for k in (1,10,14,18,22,30)}
    return dict(seconds=duration, observed_draws=raw, observed_models=real, events=dict(totals),
                missing_states=omissions(tr, ids, closed, waiting),
                ignored_stale_callbacks=v["stale"],
                optimistic_after_n_accepted=ceiling, physical_improvement_verified=False)


if __name__ == "__main__":
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("name",help="minute, long, parallel, or a verified local chain_*.json basename")
    args = parser.parse_args()
    print(json.dumps(assess(args.name), sort_keys=True))
