"""Run bounded, fresh turn sequences. Only synthetic geometry leaves the driver."""
import argparse
from collections import Counter
import gc
import json

import trial
from camera import (B_SHORT, FOCAL, LEVELS, cases, eye_pair, np, optics,
                    package, stereo)
from geometry_v11.v21.guided import Route


def exposure(case,w,index):
    obs,gt = optics(case,w,B_SHORT)
    truth = dict(dims=tuple(gt['dims']),rig_range_mm=float(gt['rig_range_mm']),
                 hidden=bool(case.occluded),clipped=bool(gt['clipped']))
    eyes,cam = obs['eyes'],obs['cam']
    del obs,gt
    frames = []
    for k in range(8):
        pair = eye_pair(eyes,case.seed+99000*index,k)
        frames.append(package(pair,*stereo(pair)))
    return tuple(frames),cam,truth


def run_one(case,w):
    route = Route()
    log = []
    item = case
    for i in range(3):
        trial.budget()
        frames,cam,gt = exposure(item,w,i)
        outcome = route.observe(frames,cam)
        del frames
        info = outcome['trace']
        assert not any(info[k] for k in ('metric_authorized','accuracy_verified','identity_verified'))
        assert info['advisory_only'] and info['stage']==i+1
        # Freeze the next action before simulating operator error and before
        # scoring this estimate. No historical geometry is returned on loss.
        command = outcome['command']
        proposal = outcome['local']
        revision = outcome['revised']
        evidence = dict(reason=info['reason'],transfer=info['transfer'],
                        print_cycle=info['print_cycle'],turn=command,
                        turn_seen=info.get('turned_deg'),clipped=gt['clipped'],
                        occluded=gt['hidden'],ms=round(info['total_ms'],3))
        for name,box in (('local',proposal),('panel',revision if revision else proposal)):
            grade = trial.grade(box,gt,LEVELS[case.distance])
            if gt['clipped'] or gt['hidden']:
                grade.update(sides=False,volume=False,five=False)
            evidence[name] = grade
        log.append(evidence)
        if not command or command['action']!='turn':
            break
        assert i < 2
        delay = np.random.default_rng([case.seed,411+i]).uniform(-2.5,2.5)
        item = item.rotate(command['delta_deg']+delay)
    return dict(case=case.seed,width=w,trail=log,simulation=True,metric_authorized=False)


def totals(batch):
    eligible = [r['trail'] for r in batch if not (r['trail'][0]['occluded'] or r['trail'][0]['clipped'])]
    adverse = [r['trail'] for r in batch if r['trail'][0]['occluded'] or r['trail'][0]['clipped']]
    results = {}
    for name,idx,method in (('first',0,'local'),('next',1,'local'),
                            ('last',2,'local'),('rechecked',2,'panel')):
        rows = [p[min(idx,len(p)-1)][method] for p in eligible]
        results[name] = {k:sum(r[k] for r in rows) for k in ('model','sides','volume','five')}
        if idx:
            results[name]['gain'] = sum(not p[0]['local']['five'] and r['five'] for p,r in zip(eligible,rows))
            results[name]['loss'] = sum(p[0]['local']['five'] and not r['five'] for p,r in zip(eligible,rows))
    return dict(width=batch[0]['width'], full_view=len(eligible),adverse=len(adverse),
                adverse_models=sum(any(s['panel']['model'] for s in p) for p in adverse),
                three_stops=sum(len(t)==3 for t in eligible),
                miss=sum(t[-1]['reason']=='turn_missed' for t in eligible),
                verdict=dict(Counter(t[-1]['transfer'] for t in eligible)),
                results=results,peak_mib=trial.budget(),simulation=True,metric_authorized=False)


def run():
    p = argparse.ArgumentParser()
    p.add_argument('--width',type=int,choices=tuple(FOCAL))
    args = p.parse_args()
    trial.start()
    for w in ((args.width,) if args.width else (640,1280)):
        batch = []
        for sample in cases():
            r = run_one(sample,w)
            batch.append(r)
            print(json.dumps(r,allow_nan=False),flush=True)
            gc.collect()
        print(json.dumps(totals(batch),allow_nan=False),flush=True)


if __name__=='__main__':
    run()
