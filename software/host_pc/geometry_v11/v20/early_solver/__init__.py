"""Three independent batch fits, plus a separate identity witness.

Never pre-select correspondences from a later stage. All three fits use
two-point columns. Keep exactly the reference Plan format: schedule and
cost belong in the performance log, never in the payload digest.
"""

from concurrent.futures import ThreadPoolExecutor
from hashlib import sha256
import json
from time import perf_counter

from ... import measure
from ...panels import need
from .. import (
    constrained,
    differential,
    hd,
    hd_probe,
    print_fast,
    still_fast,
    faceprint,
)
from ..constrained import ground


def _tick():
    return None


def _measure(log, key, fn, *args, **kw):
    start = perf_counter()
    try:
        return fn(*args, **kw)
    finally:
        log[key] = 1000.0 * (perf_counter() - start)


def _solve(visits, cam, check, log):
    """Keep both training passes and the independent transfer test."""
    result = {}
    try:
        check()
        layout = print_fast.Ground.make(visits)
        p, trace = _measure(
            log,
            "shape_ms",
            differential.fit,
            layout,
            visits,
            cam,
            layout.start,
            batched=True,
            checkpoint=check,
        )
        result["shape"] = dict(
            reason="ok", trace=[trace], **ground.describe(layout, p, visits, cam)
        )
    except measure.NUMERIC as ex:
        result["shape"] = dict(reason=str(ex)[:96], candidates=[])
        result["linked"] = dict(reason="missing_shape", candidates=[])
        return result
    train = [v.train for v in visits]
    contacts, steps = [], []
    try:
        for i in range(2):
            check()
            net = _measure(
                log, f"match_{i}_ms", layout.print_net, p, cam, train, checkpoint=check
            )
            contacts.append(net.trace())
            p, trace = _measure(
                log,
                f"fit_{i}_ms",
                differential.fit,
                layout,
                visits,
                cam,
                p,
                net,
                batched=True,
                checkpoint=check,
            )
            steps.append(trace)
        result["linked"] = dict(
            reason="ok",
            associations=contacts,
            trace=steps,
            **ground.describe(layout, p, visits, cam),
        )
    except measure.NUMERIC as ex:
        result["linked"] = dict(
            reason=str(ex)[:96], associations=contacts, candidates=[]
        )
        return result
    try:
        check()
        other = _measure(
            log,
            "holdout_ms",
            layout.print_net,
            p,
            cam,
            [v.check for v in visits],
            checkpoint=check,
        )
        result["linked"]["print_check"] = faceprint.confirm(
            other, layout.print_state(p)
        )
        result["linked"]["transfer"] = "ok"
    except measure.NUMERIC as ex:
        result["linked"]["transfer"] = str(ex)[:96]
    return result


def freeze(
    visits,
    *,
    confirmed,
    same_support,
    checkpoint=None,
    stats=None,
    batched=True,
    parallel=True,
):
    """Use exactly three verified bursts. No optional pair ablations."""
    need(confirmed is True and same_support is True, "witness_required")
    need(len(visits) == 3, "three_static_visits_required")
    need(type(batched) is bool and type(parallel) is bool, "invalid_schedule")
    check = _tick if checkpoint is None else checkpoint
    check()
    cam = hd_probe.camera(visits[0].cam, require_hd=True)
    need(all(v.cam == cam for v in visits), "sensor_changed")
    need(
        all(len(v.signatures) == 16 for v in visits)
        and len({h for v in visits for h in v.signatures}) == 48,
        "reused_exposure",
    )
    slots = [still_fast._Residuals(v) for v in visits]
    record = {"parallel": parallel, "batched": batched}
    witness = {}

    def identify():
        return _measure(
            witness, "identity_ms", constrained._identity, tuple(visits), cam
        )

    def solve():
        if not batched:
            return ground.solve(slots, cam, prints=True)
        return _solve(slots, cam, check, record)

    try:
        if parallel:
            with ThreadPoolExecutor(1, thread_name_prefix="v20-identity") as worker:
                job = worker.submit(identify)
                fits = _measure(record, "fit_ms", solve)
                check()
                identity = job.result()
        else:
            fits = _measure(record, "fit_ms", solve)
            check()
            identity = identify()
        check()
        body = dict(
            cam=cam,
            fits=fits,
            independent=[v.describe() for v in visits],
            continuity=identity,
            diagnostic_only=True,
        )
        raw = json.dumps(
            hd._plain(body), sort_keys=True, allow_nan=False, separators=(",", ":")
        ).encode("utf-8")
        check()
        return constrained.Plan(raw, sha256(raw).hexdigest())
    finally:
        for slot in slots:
            slot.recent.clear()
        if stats is not None:
            stats.update(record)
            stats.update(witness)
