"""One call per original branch. The only inputs are from the frozen arm."""
from collections import defaultdict
from hashlib import sha256
import pickle
from time import perf_counter_ns as clock

import predict_pairs as p
from geometry_v11 import field_solve
from geometry_v11.joint import facets
from geometry_v11.optics import anchor, bootstrap
from geometry_v11.v19 import cold_groups, cold_sides, track_seed
from study import need
from timers import observe


TARGETS = dict(accumulate=cold_sides.accumulate, hypotheses=cold_sides.hypotheses,
               transitions=cold_sides.transitions, triples=cold_groups.triples,
               boundary=cold_sides.boundary, outline=facets.outlines,
               evaluate=bootstrap.evaluate, adjust=anchor.adjust,
               adjudicate=track_seed.adjudicate, witness=field_solve.witness)


def summarize(calls, steps, primary, ns):
    by = defaultdict(list)
    rows = None
    for name, parent, elapsed, why, result in calls:
        # outlines() is also used during evaluate(), already charged there.
        if name == "outline" and parent != "hypotheses":
            continue
        by[name].append((elapsed, why))
        if name == "hypotheses":
            rows = result
    fits = by["evaluate"]
    witness = by["witness"]
    need(len(by["accumulate"]) == 1 and len(by["hypotheses"]) <= 1 and
         len(by["adjudicate"]) <= 1 and
         len(fits) == len(by["adjust"]) == len(rows or ()) <= 10 and
         steps == ["columns"]*len(by["hypotheses"]) + ["side_fit"]*len(fits)
                  + ["witness"]*len(witness), "unexpected_primary_order")
    need((rows is None) == (primary is None) and
         sum(why is None for _, why in fits) == len(primary or ()), "unexpected_primary_join")
    for key in TARGETS.keys() - {"adjust", "evaluate"}:
        ns[key] = sum(t for t, _ in by[key])
    ns["fits"] = [dict(ns=t, adjust=a, reason=why)
                  for (t, why), (a, _) in zip(fits, by["adjust"], strict=True)]
    ns["witnesses"] = [dict(ns=t, reason=why) for t, why in witness]
    ns["calls"] = {k:len(by[k]) for k in TARGETS}
    return rows


class Probe(p.Compare):
    def search(self, chart, nominee, ev, frames, probes, options, checkpoint, trace):
        inputs = (*ev.observed, *ev.eyes)
        need(not self.timing and trace.get("nomination_backend") == "native"
             and self.accelerated.accepts("rim", chart, inputs, self.kernels, True)
             and probes is cold_sides.Grouped and "extra" in options and "full_face" in options,
             "unexpected_development_arm")
        events, steps = [], []
        ns = dict(combine=None)
        start = clock()
        hits, _ = p.timed(lambda: self.accelerated.compute(
            "rim", chart, inputs, self.kernels, True, events.append))
        ns["rim"] = clock()-start
        start = clock()
        lid = p.pn._compute("lid", chart, inputs, self.kernels, True, checkpoint)
        ns["lid"] = clock()-start
        primary = None

        def watched(where):
            steps.append(where)
            return checkpoint(where)

        def combine(accepted):
            nonlocal primary
            now = clock()
            need(ns["combine"] is None, "duplicate_join")
            ns["combine"], primary = now-start, accepted
            if isinstance(hits, dict):
                raise ValueError(hits["reason"])
            combined = primary + hits
            return options["partition"](combined) if "partition" in options else combined

        with observe(**TARGETS) as calls:
            start = clock()
            sides = p.pn.solve.shot(lambda: track_seed.pairs(
                nominee, ev, frames, probes=probes, checkpoint=watched,
                partition=combine, full_face=options["full_face"]))
            ns["primary"] = clock()-start
        rows = summarize(calls, steps, primary, ns)
        # Hash only in memory, outside the timers. Never unpickle or publish geometry.
        self.timing.update(ns=ns, checks=len(events),
            candidates=len(hits) if isinstance(hits, list) else -1,
            rim_reason=hits.get("reason") if isinstance(hits, dict) else None,
            lid_reason=lid.get("reason"), sides_reason=sides.get("reason"),
            event_sha256=sha256(p.payload(events)).hexdigest(),
            steps_sha256=sha256(p.payload(steps)).hexdigest(),
            candidates_sha256=sha256(pickle.dumps((rows, primary, hits), protocol=5)).hexdigest())
        return lid, sides
