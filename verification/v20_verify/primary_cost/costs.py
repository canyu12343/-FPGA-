"""Scalar, integer-nanosecond projections. No solver or process imports."""
from collections import Counter
from statistics import median


def queue(g, rim, lid, rows, toll=0):
    """All rows become ready after stable ranking. One ticket per free worker.

    Tie order: owner, rim, lid. A worker receives the next intact row only
    after its previous reply. No future fit duration enters the decision.
    """
    free = [g, max(g, rim), max(g, lid)]
    assigned = []
    for cost in rows:
        lane = min(range(3), key=free.__getitem__)
        assigned.append(lane)
        free[lane] += cost + (toll if lane else 0)
    return max(free[0], free[1], free[2] if 2 in assigned else 0), assigned


def optimum(g, rim, lid, rows):
    """Exact minimum join time over all three-way row partitions, <=3**10.

    On each worker the assigned rows retain their relative order. For fixed
    assignment all have the same release time, hence subset sums suffice.
    An unused lid does not block join, but still blocks final completion.
    """
    sums = [0]
    for cost in rows:
        sums += [x+cost for x in sums]
    best = max(g+sums[-1], rim)
    for owner, local in enumerate(sums):
        if g+local >= best:
            continue
        rest = (len(sums)-1)^owner
        helper = rest
        while True:
            top = rest^helper
            best = min(best, max(g+local, max(g, rim)+sums[helper],
                                 max(g, lid)+sums[top] if top else 0))
            if not helper:
                break
            helper = (helper-1)&rest
    return best


def forecast(t):
    rows = [r["ns"] for r in t["fits"]]
    total = sum(rows)
    main, join, rim, lid = (t[k] for k in ("primary", "combine", "rim", "lid"))
    if join is None:
        if rows:
            raise ValueError("fits_without_join")
        join = main  # Both helpers still drain on a pre-join refusal.
    g, post = join-total, main-join
    gen = t["accumulate"] + t["hypotheses"]
    adjust = sum(r["adjust"] for r in t["fits"])
    children = ("boundary", "triples", "outline", "transitions")
    stages = [t[k] for k in (*children, "accumulate", "hypotheses", "adjudicate")]
    if (len(rows) > 10 or gen > g or t["adjudicate"] > post or
            sum(t[k] for k in children) > t["hypotheses"] or
            any(not 0 <= r["adjust"] <= r["ns"] for r in t["fits"]) or
            any(type(x) is not int or x < 0 for x in (g, post, rim, lid, adjust, *stages, *rows))):
        raise ValueError("invalid_timeline")

    def finish(ready):
        return max(lid, max(rim, ready)+post)

    base = finish(join)
    ready, assignment = queue(g, rim, lid, rows)
    best = optimum(g, rim, lid, rows)
    if best > ready or finish(best) > base:
        raise ValueError("invalid_assignment")
    gains = dict(fifo=base-finish(ready), optimum=base-finish(best),
                 fifo_1ms=base-finish(queue(g, rim, lid, rows, 1_000_000)[0]))
    # Independent one-factor sensitivity, never combined with helpers.
    for k, cost in dict(generation=gen, fits=total, adjust=adjust, both=gen+total,
                        **{s:t[s] for s in (*children, "accumulate", "hypotheses")}).items():
        gains[k+"_2x"] = base-finish(join-cost//2)
        gains[k+"_ceiling"] = base-finish(join-cost)
    return dict(modeled_base_ns=base, after_join_ns=post if t["combine"] is not None else None,
                fifo_rim=assignment.count(1),
                fifo_lid=assignment.count(2), gain_ns=gains)


def report(cases):
    measured = [c for c in cases if c["projection"] is not None]
    timings = [c["time"]["ns"] for c in measured]
    def ms(values):
        seq = [n/1e6 for n in values if n is not None]
        return dict(n=len(seq), median=median(seq), total=sum(seq), maximum=max(seq)) if seq else None

    names = ("accumulate","hypotheses","boundary","triples","outline","transitions",
             "combine","adjudicate","witness","primary","rim","lid")
    stages = {k:ms(t[k] for t in timings) for k in names}
    stages.update(generation=ms(t["accumulate"]+t["hypotheses"] for t in timings),
                  fit=ms(sum(r["ns"] for r in t["fits"]) for t in timings),
                  adjust=ms(sum(r["adjust"] for r in t["fits"]) for t in timings),
                  other_fit=ms(sum(r["ns"]-r["adjust"] for r in t["fits"]) for t in timings),
                  after_join=ms(c["projection"]["after_join_ns"] for c in measured))
    def gains(group):
        results = {}
        for key in measured[0]["projection"]["gain_ns"]:
            series = [c["projection"]["gain_ns"][key] for c in group]
            if series:
                results[key] = dict(ms(series), at_least_40ms=sum(n>=40_000_000 for n in series),
                                    slower=sum(n < 0 for n in series))
        return results
    return dict(windows=len(cases), measured=len(measured), measured_ms=stages,
                modeled_base_ms=ms(c["projection"]["modeled_base_ns"] for c in measured),
                modeled_gain_ms=gains(measured),
                final_ok_gain_ms=gains([c for c in measured if c["final_reason"] is None]),
                rows=Counter(str(len(t["fits"])) for t in timings),
                fits=Counter(r["reason"] or "ok" for t in timings for r in t["fits"]),
                witnesses=Counter(r["reason"] or "ok" for t in timings for r in t["witnesses"]),
                branches={k:Counter(c["time"][k+"_reason"] or "ok" for c in measured)
                          for k in ("rim", "lid", "sides")},
                not_entered=Counter(c["final_reason"] or "ok" for c in cases if c["projection"] is None),
                final=Counter(c["final_reason"] or "ok" for c in cases),
                no_join=sum(t["combine"] is None for t in timings),
                peak={k:max(c["peak"][k] for c in cases) for k in cases[0]["peak"]})
