"""Sealed three-view solve in the single geometry process.

Do not mutate the reference early_solver or patch global functions. This
schedule explicitly accounts for each pass, preserves the transfer test, and
emits the existing byte format so earlier receipts can be compared directly.
"""

from concurrent.futures import ThreadPoolExecutor
from hashlib import sha256
import json

from ... import measure
from ...panels import need
from .. import constrained, early_solver, faceprint, fast_freeze, hd, hd_probe, still_fast
from ..constrained import ground


def fits(slots, cam, log, check):
    result = {}
    phase = 'shape'
    ties, steps = [], []

    def call(label, fun, *args, **kwargs):
        check()
        return early_solver._measure(log, label, fun, *args, **kwargs)

    try:
        layout = call('layout_ms', fast_freeze.layout_factory, slots)
        p, trace = call('shape_ms', fast_freeze.fit, layout, slots, cam, layout.start,
                        batched=True, checkpoint=check)
        result['shape'] = dict(reason='ok', trace=[trace],
                               **ground.describe(layout, p, slots, cam))
        phase = 'linked'
        train = [s.train for s in slots]
        for index in range(2):
            net = call(f'match_{index}_ms', layout.print_net, p, cam, train, checkpoint=check)
            ties.append(net.trace())
            p, trace = call(f'fit_{index}_ms', fast_freeze.fit, layout, slots, cam, p, net,
                            batched=True, checkpoint=check)
            steps.append(trace)
        result['linked'] = dict(reason='ok', associations=ties, trace=steps,
                                **ground.describe(layout, p, slots, cam))
        phase = 'transfer'
        unseen = call('holdout_ms', layout.print_net, p, cam, [s.check for s in slots],
                      checkpoint=check)
        result['linked']['print_check'] = faceprint.confirm(unseen, layout.print_state(p))
        result['linked']['transfer'] = 'ok'
    except measure.NUMERIC as exc:
        reason = str(exc)[:96]
        if phase == 'shape':
            result['shape'] = dict(reason=reason, candidates=[])
            result['linked'] = dict(reason='missing_shape', candidates=[])
        elif phase == 'linked':
            result['linked'] = dict(reason=reason, associations=ties, candidates=[])
        else:
            result['linked']['transfer'] = reason
    return result


def freeze(visits, *, confirmed, same_support, stats, checkpoint, parallel=True):
    need(confirmed is True and same_support is True, 'witness_required')
    need(len(visits) == 3, 'three_static_visits_required')
    need(type(parallel) is bool, 'invalid_schedule')
    checkpoint()
    cam = hd_probe.camera(visits[0].cam, require_hd=True)
    need(all(v.cam == cam for v in visits), 'sensor_changed')
    need(all(len(v.signatures) == 16 for v in visits) and
         len({item for v in visits for item in v.signatures}) == 48, 'reused_exposure')
    slots = [still_fast._Residuals(v) for v in visits]
    record = dict(parallel=parallel, batched=True, implementation='geometry_lane')
    identity = {}

    def identify():
        return early_solver._measure(identity, 'identity_ms', constrained._identity,
                                     tuple(visits), cam)

    def solve():
        return early_solver._measure(record, 'fit_ms', fits, slots, cam, record, checkpoint)

    try:
        if parallel:
            with ThreadPoolExecutor(1, thread_name_prefix='geometry-identity') as worker:
                job = worker.submit(identify)
                trained = solve()
                checkpoint()
                continuity = job.result()
        else:
            trained = solve()
            checkpoint()
            continuity = identify()
        checkpoint()
        payload = dict(cam=cam, fits=trained, continuity=continuity,
                       independent=[v.describe() for v in visits], diagnostic_only=True)
        raw = json.dumps(hd._plain(payload), sort_keys=True, allow_nan=False,
                         separators=(',', ':')).encode('utf-8')
        checkpoint()
        return constrained.Plan(raw, sha256(raw).hexdigest())
    finally:
        for slot in slots:
            slot.recent.clear()
        stats.update(record)
        stats.update(identity)
