"""Experimental three-visit floor anchor. No score, device or file access.

Call sample(first8, visit) while the corresponding STILL frames are present,
then estimate(visits, original_plan, samples) before supplying any LIVE rows.
An experiment is diagnostic only, including after both historical reviews.
"""
from dataclasses import dataclass
from hashlib import sha256
import json

from ... import measure
from ...panels import need
from .. import constrained, hd
from . import cross, geometry
from .support import Support, sample

__all__ = ["Support", "sample", "Trial", "estimate", "review"]
ERR = (*measure.NUMERIC, IndexError, KeyError, TypeError, AttributeError, OverflowError)
FLAGS = dict(diagnostic_only=True, metric_authorized=False, accuracy_verified=False,
             identity_verified=False, accepted=False)


@dataclass(frozen=True, repr=False)
class Trial:
    original: constrained.Plan
    plan: constrained.Plan
    scale: float
    reason: str
    audit: dict

    @property
    def proposed(self):
        return self.plan is not self.original


def estimate(visits, plan, samples=None):
    """A rejected observation returns the exact old Plan object and scale 1."""
    audit = dict(source=plan.digest, **FLAGS)
    try:
        frozen = plan.unpack()
        layout, cam, p, boxes = geometry.recover(visits, frozen)
        need(samples is not None, "missing_floor_samples")
        scale = cross.evaluate(visits, samples, boxes, cam, layout.layout.vertical, p[3], audit)
        linked = geometry.propose(layout, visits, cam, p, scale, audit)
        audit["print_check"] = linked["print_check"]
        frozen["fits"]["linked"] = linked
        frozen["floor_anchor"] = dict(source=plan.digest, scale=scale, evidence=audit)
        raw = json.dumps(hd._plain(frozen), sort_keys=True, allow_nan=False,
                         separators=(",", ":")).encode("utf-8")
        result = constrained.Plan(raw, sha256(raw).hexdigest())
        return Trial(plan, result, scale, "ok", hd._plain(audit))
    except ERR as exc:
        return Trial(plan, plan, 1., str(exc)[:96] or "invalid_evidence", hd._plain(audit))


def review(trial, live, *, independent):
    """Run both unmodified veto chains. Never promote a failed prior.

    The returned checks are historical diagnostic results. The outer record
    never authorizes publication. Only a digest selects between frozen plans.
    """
    original, candidate = trial.original, trial.plan
    status = dict(**FLAGS, used=False, scale=1., selected=original.digest,
                  candidate=None, original=None, reason=trial.reason)
    try:
        a = constrained.review(original, live, independent=independent)
        status["original"] = a
        if not trial.proposed:
            return status
        body = candidate.unpack()
        stamp = body["floor_anchor"]
        need(stamp["source"] == original.digest and stamp["scale"] == trial.scale
             and stamp["evidence"] == trial.audit and trial.reason == "ok", "different_trial")
        b = constrained.review(candidate, live, independent=independent)
        status["candidate"] = b
        if not a["accepted"]:
            status["reason"] = "prior_"+a["reason"]
        elif not b["accepted"]:
            status["reason"] = "candidate_"+b["reason"]
        else:
            status.update(used=True, scale=trial.scale, selected=candidate.digest, reason="ok")
    except ERR as exc:
        status["reason"] = str(exc)[:96] or "review_failed"
    return status
