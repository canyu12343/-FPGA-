"""Exact local comparisons without patching modules, fitting, file or camera IO."""
from collections import Counter
from statistics import median
from time import perf_counter_ns

import numpy as np

from geometry_v11 import field_corner, measure
from geometry_v11.joint import facets
from geometry_v11.panels import need
from geometry_v11.v19 import cold_groups, cold_seed, cold_sides
from geometry_v11.v20.reentry import cold_math


def _same(a, b, at):
    if type(a) is not type(b):
        raise AssertionError(at + ": type")
    if isinstance(a, field_corner.Profile):
        _same(vars(a), vars(b), at)
    elif isinstance(a, dict):
        if list(a) != list(b):
            raise AssertionError(at + ": keys")
        for k in a:
            _same(a[k], b[k], f"{at}.{k}")
    elif isinstance(a, (tuple, list)):
        if len(a) != len(b):
            raise AssertionError(at + ": count")
        for i, (x, y) in enumerate(zip(a, b)):
            _same(x, y, f"{at}[{i}]")
    elif isinstance(a, (float, np.generic, np.ndarray)):
        x, y = np.asarray(a), np.asarray(b)
        if x.dtype != y.dtype or x.shape != y.shape or x.tobytes() != y.tobytes():
            raise AssertionError(at + ": numeric bits")
    elif a != b:
        raise AssertionError(at + ": value")


def _outcome(f, *args):
    try:
        return True, f(*args)
    except measure.NUMERIC as exc:
        return False, (type(exc), str(exc))


def _nominee(base, eyes, kernels):
    chart = cold_seed.prepare(base, eyes)
    if not cold_math.attach(chart, kernels):
        raise RuntimeError("required_native_nomination")
    return chart


def _reference(chart, eyes, merit, profile, strips):
    (roof, y1), (foot, y0) = strips
    need(min(roof, foot) > .18, "no_consistent_boundaries")
    box = field_corner.Chart((chart.n, y0), chart.cam).box(profile, y0-y1)
    outline = facets.outlines(chart, eyes, box)
    merit *= roof*foot*(.15+outline["score"])**2
    return merit, profile, box, outline


def compare(candidate, base, eyes, cols, *, repeats=0, limit=10):
    """Start after the unchanged accumulate(). Compare even losing triples."""
    a, b = (_nominee(base, eyes, candidate.kernels) for _ in range(2))
    search = candidate.search(b, eyes)
    tally = Counter()
    for i, mode in enumerate(cold_groups.modes(cols)):
        tally["modes"] += 1
        old = _outcome(cold_sides.transitions, a, eyes, cols, mode)
        new = _outcome(search.transitions, cols, mode)
        _same(old, new, f"mode[{i}].peaks")
        if not old[0]:
            tally["rejected_scan"] += 1
            continue
        # Same triples routine, same values on input. Never mutate the shared columns.
        ok, triples = _outcome(cold_groups.triples, a, cols, mode, old[1])
        if not ok:
            tally["rejected_triples"] += 1
            continue
        for j, (merit, profile, height) in enumerate(triples):
            at = f"mode[{i}].triple[{j}]"
            tally["profiles"] += 1
            old = _outcome(lambda: tuple(cold_sides.boundary(a, eyes, profile, height, upper)
                                         for upper in (True, False)))
            new = _outcome(lambda: search.strips(profile, height)[1])
            _same(old, new, at+".strips")
            if not old[0]:
                tally["rejected_strip"] += 1
                continue
            old = _outcome(_reference, a, eyes, merit, profile, old[1])
            new = _outcome(search.evaluate, merit, profile, height)
            _same(old, new, at+".row")
            tally["rough" if old[0] else "rejected_row"] += 1

    # Do not time diagnostics. Warm both paths, alternate order on fresh charts.
    times = ([], [])
    for k in range(repeats+1):
        rows = [None, None]
        for side in (k % 2, 1-k % 2):
            chart = _nominee(base, eyes, candidate.kernels)
            run = (cold_sides.Grouped, candidate)[side].hypotheses
            start = perf_counter_ns()
            rows[side] = _outcome(run, chart, eyes, cols, limit)
            elapsed = perf_counter_ns()-start
            if k:
                times[side].append(elapsed/1.e6)
        _same(*rows, "ranked")
    result = dict(tally, selected=len(rows[0][1]) if rows[0][0] else 0,
                  refused=not rows[0][0])
    if repeats:
        result.update(ref_ms=median(times[0]), candidate_ms=median(times[1]),
                      saved_ms=median(x-y for x, y in zip(*times)))
    return result
