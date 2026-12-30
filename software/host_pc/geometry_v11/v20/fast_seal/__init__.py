"""Single-pass review with sparse construction of the full binocular probe.

Original checks retain the immutable-array guard from review_once. All new
candidates see all three independent LIVE witnesses, in the original order.
No observations or decisions are cached across calls.
"""
from itertools import combinations
from time import perf_counter, thread_time

import numpy as np

from ... import measure
from ...panels import need
from .. import constrained as ref, review_once
from .bands import Sites
from .rows import support

__all__ = ["support", "review"]


def _add(stats, key, value=1):
    if stats is not None:
        stats[key] = stats.get(key, 0) + value


def _one(model, cam, group, stats):
    if model is None:
        return review_once.one(model, cam, review_once.planes(group))
    need(len(group) == 3, "missing_live_exposure")
    start = perf_counter()
    old = ref.hd_probe.prepare_q6(cam, model)
    sparse = perf_counter()
    inner, count = support(model, cam, stats=stats)
    ready = perf_counter()
    sites = Sites(model, cam, old, inner)
    staged = perf_counter()
    _add(stats, "band_sites_ms", (staged-ready)*1000.)
    frames, first = [], None
    trust_s = 0.
    for fields in group:
        q = fields["disp_q"]
        begin = perf_counter()
        reliable = sites.trust(q, fields["conf"])
        trust_s += perf_counter()-begin
        prior, full = old(q, reliable), inner(q, reliable)
        edge = None
        if len(sites.bands) == 2:
            edge = sites.border(q, reliable)
        else:
            try:
                ref.solid_evidence.outside(model, cam, (q, reliable))
            except measure.NUMERIC as exc:
                edge = str(exc)[:96]
        # Keep the first ordered failure without eliding later witnesses.
        if first is None:
            if not full["ok"]:
                first = "full_" + full["reason"]
            elif not set(prior["supported"]) >= {1, 2}:
                first = "both_walls_required"
            elif any(f["conflict"] and (f["face"] != 0 or count.get(0) != 0)
                     for f in prior["faces"]):
                first = "original_conflict"
            elif edge is not None:
                first = edge
        frames.append(dict(old=prior["reason"], full=full["reason"],
                           border="ok" if edge is None else edge, supported=full["supported"],
                           conflict=[f["face"] for f in full["faces"] if f["conflict"]]))
    _add(stats, "witness_ms", (perf_counter()-staged-trust_s)*1000.)
    _add(stats, "mask_ms", trust_s*1000.)
    _add(stats, "sparse_ms", (sparse-start)*1000.)
    _add(stats, "support_ms", (ready-sparse)*1000.)
    if first is not None:
        return dict(strict=False, reason=first[:96], frames=frames, original=None)
    reasons = [r["old"] for r in frames]
    legacy = all(reason == "ok" for reason in reasons)
    passed = all(r["old"] == r["full"] == r["border"] == "ok" for r in frames)
    record = dict(eligible_pixels=[count.get(k, 0) for k in range(3)], original=reasons,
                  legacy_ok=legacy, roof_visible_support=count.get(0, 0) > 0)
    reason = "ok" if passed else ("frame_veto" if legacy else "historical_veto")
    return dict(strict=passed, reason=reason, frames=frames, original=record)


def _checks(plan, groups, originals, stats):
    schedule = {}
    for key, fit in plan["fits"].items():
        ids = tuple(map(int, key[-2:])) if key.startswith("pair") else (0, 1, 2)
        need(tuple(sorted(set(ids))) == ids and set(ids) <= {0, 1, 2}, "invalid_baseline")
        models = fit["candidates"]
        schedule[key] = dict(zip(ids, models, strict=True)) if models else {}
    cam = plan["cam"]
    base, seeds, checks = [], [], {key: [] for key in schedule}
    for i, (seed, group) in enumerate(zip(plan["independent"], groups, strict=True)):
        proposal = seed["proposal"]
        record = originals[i] if originals else None
        if (type(record) is review_once.Original and record.match(proposal, cam, group)):
            evidence = record.proof()
            _add(stats, "reused")
        else:
            evidence = _one(proposal, cam, group, stats)
            _add(stats, "rechecked")
        base.append(evidence)
        original = evidence["original"] if seed["original_available"] else None
        reason = ("ok" if original else evidence["reason"]) if seed["original_available"] else seed["reason"]
        seeds.append(dict(model=proposal if original else None, window=original, reason=reason))
        for key, models in schedule.items():
            if i in models:
                checks[key].append(_one(models[i], cam, group, stats))
    return seeds, base, checks


def review(plan, live, *, independent, originals=(), stats=None):
    """Same contract as review_once.review. Optional counters contain no images."""
    if stats is not None:
        start, cpu = perf_counter(), thread_time()
    need(independent is True and len(live) == 3, "three_live_sequences_required")
    need(type(originals) is tuple and len(originals) in (0, 3), "wrong_originals")
    frozen = plan.unpack()
    groups = [ref._fields(row, 3) for row in live]
    for key in ("disp_q", "conf"):
        planes = [f[key] for group in groups for f in group]
        need(not any(np.shares_memory(a, b) for a, b in combinations(planes, 2)), "repeated_live")
    seeds, base, checks = _checks(frozen, groups, originals, stats)
    original_ok = all(s["original_available"] and b["strict"]
                      for s, b in zip(frozen["independent"], base, strict=True))
    tested = checks["linked"]
    linked_ok = len(tested) == 3 and all(row["strict"] for row in tested)
    linked, witness = frozen["fits"]["linked"], frozen["continuity"]
    vetoes = []
    if not original_ok:
        vetoes.append("independent_veto")
    if linked["reason"] != "ok":
        vetoes.append(linked["reason"])
    elif linked.get("stability") != "ok":
        vetoes.append(linked["stability"])
    if linked.get("transfer") != "ok":
        vetoes.append(linked.get("transfer", "missing_transfer"))
    if not linked_ok:
        vetoes.append("live_veto")
    if witness["additional_veto"]:
        vetoes.append(witness["reason"])
    detail = dict(frozen=plan.digest, independent=base, checks=checks, vetoes=vetoes,
                  windows=[s["original"] for s in tested], print_check=linked.get("print_check", []))
    result = dict(accepted=not vetoes, reason=vetoes[0] if vetoes else "ok",
                  identity_verified=False, diagnostic_only=True, accuracy_verified=False,
                  repeat_only=True, shared_center=False, metric_authorized=False,
                  legacy_ok=original_ok and linked_ok, continuity=witness, seeds=seeds, detail=detail)
    if not vetoes:
        result["views"] = linked["candidates"]
    if stats is not None:
        _add(stats, "thread_cpu_ms", (thread_time()-cpu)*1000.)
        _add(stats, "wall_ms", (perf_counter()-start)*1000.)
    return result
