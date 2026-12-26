"""Equivalent candidate ordering with deferred eight-exposure witnesses.

Every proposal still undergoes the existing optical, geometric and flat-wall
tests. The witness never changes a score. Once the highest-ranked *witnessed*
proposal is known, we ask the production selector if another proposal could
veto it, even assuming the other proposal has a perfect witness. Only if
the answer is no can its additional pixel pass be omitted.
"""
from .. import field_solve, measure
from ..joint import facets, uprights
from ..optics import bootstrap


def adjudicate(candidates, frames, cam):
    """Return (box, proof, work). Stable ordering and every veto are retained."""
    rows = sorted(candidates, key=lambda item: -item[1]["score"])
    certified = []
    checked = 0
    for box, proof in rows:
        if certified:
            # No new score, ambiguity tolerance or overlap threshold here.
            # Ask the *same* selector. Any numerical rejection, including a
            # potentially competing solid, requires its real witness below.
            try:
                winner, _ = facets.choose((certified[0], (box, proof)))
            except measure.NUMERIC:
                pass
            else:
                if winner is certified[0][0]:
                    continue
        checked += 1
        try:
            votes = field_solve.witness(box["corners"], frames, cam)
        except measure.NUMERIC:
            continue
        certified.append((box, dict(proof, observations=votes)))
    model, info = facets.choose(certified)
    return model, info, dict(witnessed=len(certified), witness_checked=checked,
                             witness_skipped=len(rows)-checked)


def pairs(chart, ev, frames, *, probes=None):
    """Drop-in counterpart of optics.bootstrap.pairs for a measured floor."""
    q, valid = ev.observed
    scan = uprights if probes is None else probes
    search = facets if probes is None else probes
    columns = scan.accumulate(chart, q, valid)
    hits = []
    for row in search.hypotheses(chart, ev.eyes, columns):
        try:
            hits.append(bootstrap.evaluate(chart, q, valid, ev.eyes, columns, row))
        except measure.NUMERIC:
            continue
    model, info, _ = adjudicate(hits, frames, chart.cam)
    return model, info
