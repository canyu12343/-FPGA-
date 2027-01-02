"""Causal proposal -> rotate -> re-render -> re-match -> re-check.

All outcomes are synthetic. A stop instruction carries no decision of
accuracy. A previous model is never returned as the current observation.
"""
from collections import Counter
from time import perf_counter
import gc
import json
import argparse

from camera import (B_SHORT, FOCAL, LEVELS, cases, eye_pair, np, optics,
                    package, stereo)
import trial
from geometry_v11.v21 import assess, next_view


def action(proposal,cam):
    """One action from the current observed 8-frame nomination alone."""
    if proposal is None:
        return 'no_seed', 0.
    r = next_view.propose(np.asarray(proposal['corners']),cam)
    assert r['advisory_only'] and not any(
        r[v] for v in ('metric_authorized','measurement_pass','accuracy_verified'))
    return r['action'], float(r['delta_deg'] or 0.)


def views(first,cam):
    if first is None:
        return {'plus35':('no_seed',0.),'minus35':('no_seed',0.),'guided':('no_seed',0.)}
    return {'plus35':('turn',35.),'minus35':('turn',-35.),'guided':action(first,cam)}


def capture(case,w,stop):
    """A new physical camera exposure sequence each time. No texture transfer."""
    trial.budget()
    obs,truth = optics(case,w,B_SHORT)
    target = dict(dims=tuple(truth['dims']), rig_range_mm=float(truth['rig_range_mm']),
                  clipped=bool(truth['clipped']), hidden=bool(case.occluded))
    pair,cam = obs['eyes'], obs['cam']
    del obs,truth
    frames = []
    for t in range(8):
        eyes = eye_pair(pair, case.seed+stop*99000,t)
        frames.append(package(eyes,*stereo(eyes)))
    seed,confirmed,audit = assess.evaluate(frames,cam)
    return (seed,confirmed,audit['reason']),cam,target


def score(data,truth,tolerance):
    out = trial.grade(data[1],truth,tolerance)
    if truth['clipped'] or truth['hidden']:
        # The rotating policy cannot earn a pass on a cropped/blocked stop.
        out.update(sides=False,volume=False,five=False)
    return dict(out,seed=data[0] is not None, reason=data[2],
                clipped=truth['clipped'],occluded=truth['hidden'])


def examine(case,w):
    original,cam,truth = capture(case,w,0)
    # Fix all actions before rendering a single new angle. A rejected
    # nomination can still guide repositioning, but has no metric output.
    t = perf_counter()
    actions = views(original[0],cam)
    dt = (perf_counter()-t)*1000.
    # A paired turn error per target is common to all policies, hidden from
    # the estimator. It stays inside the smaller planning tolerance.
    error = np.random.default_rng([case.seed, 411]).uniform(-2.5,2.5)
    slot = {}
    answers = {}
    for key,(decision,turn) in actions.items():
        if decision == 'turn':
            if turn not in slot:
                result,_,after = capture(case.rotate(turn+error),w,1)
                slot[turn] = result,after
            results,target = slot[turn]
        elif decision == 'stop':
            results,target = original,truth
        else:
            results,target = (None,None,decision),truth
        answers[key] = (results,target)
    grade = LEVELS[case.distance]
    return dict(width=w,case=case.seed,actions=actions,advice_ms=round(dt,3),
                initial=score(original,truth,grade),
                after={k:score(data,target,grade) for k,(data,target) in answers.items()})


def totals(rows):
    valid = [r for r in rows if not (r['initial']['clipped'] or r['initial']['occluded'])]
    out = {}
    for k in ('initial','plus35','minus35','guided'):
        arm = [r['initial'] if k=='initial' else r['after'][k] for r in valid]
        out[k] = {field:sum(bool(item[field]) for item in arm)
                  for field in ('seed','model','clipped','sides','volume','five')}
        out[k]['five_gain'] = sum(v['five'] and not r['initial']['five'] for v,r in zip(arm,valid))
        out[k]['five_loss'] = sum(r['initial']['five'] and not v['five'] for v,r in zip(arm,valid))
    times = [r['advice_ms'] for r in valid if r['initial']['seed']]
    return dict(width=rows[0]['width'], results=out,full_view=len(valid),
                adverse=len(rows)-len(valid),adverse_seeds=sum(
                    r['initial']['seed'] and (r['initial']['clipped'] or r['initial']['occluded'])
                    for r in rows),
                guided=dict(Counter(r['actions']['guided'][0] for r in valid)),
                median_advice_ms=float(np.median(times)) if times else None,peak_mib=trial.budget(),
                simulation=True,metric_authorized=False)


def run():
    p = argparse.ArgumentParser()
    p.add_argument('--width',type=int,choices=tuple(FOCAL))
    p.add_argument('--one',action='store_true')
    args = p.parse_args()
    trial.start()
    for w in ([args.width] if args.width else FOCAL):
        results = []
        for case in (cases()[:1] if args.one else cases()):
            result = examine(case,w)
            print(json.dumps(result,allow_nan=False),flush=True)
            results.append(result)
            gc.collect()
        print(json.dumps(totals(results),allow_nan=False),flush=True)


if __name__ == '__main__':
    run()
