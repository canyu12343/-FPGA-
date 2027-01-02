"""Two fresh stops with a free or locked box centre. Generated experiments only."""
import argparse
from collections import Counter
from dataclasses import replace
import gc
import json

import trial
from camera import FOCAL, LEVELS, cases, np
from guided_trial import exposure
from geometry_v11.v21.paired_outline import Sequence

ARMS = ('first','local','joint','pivot')


def shift(base,displacement):
    if not displacement:
        return base
    # Intentional lateral bump with the camera and ground left fixed.
    x,y = np.tan(np.deg2rad(base.offset))
    z = base.distance/np.sqrt(1.+x*x+y*y)
    return replace(base,offset=(float(np.rad2deg(np.arctan(x+displacement/z))),base.offset[1]),
                   distance=float(np.linalg.norm([z*x+displacement,y*z,z])))


def run_one(case,w,drift=0.):
    bundle = Sequence()
    a,cam,gt0 = exposure(case,w,0)
    first = bundle.advance(a,cam)
    del a
    advice = first['command']
    turned = bool(advice and advice['action']=='turn')
    if turned:
        jitter = np.random.default_rng([case.seed,411]).uniform(-2.5,2.5)
        moved = shift(case.rotate(advice['delta_deg']+jitter),drift)
        trial.budget()
        frames,cam,gt = exposure(moved,w,1)
        final = bundle.advance(frames,cam,continuous=True)
        del frames
    else:
        final,gt = first,gt0
    # The solver receives neither the case, nominal move, known placement
    # nor a score. Dimensions and range are read only after both predictions.
    bundle.close()
    info = final['trace']
    assert not any(info[k] for k in ('identity_verified','metric_authorized','accuracy_verified'))
    table = {}
    for arm in ARMS:
        p,g = (first['local'],gt0) if arm=='first' else (final[arm],gt)
        if arm in ('pivot','joint') and p is not None:
            assert final['local'] is not None
        row = trial.grade(p,g,LEVELS[case.distance])
        if g['hidden'] or g['clipped']:
            row.update(sides=False,volume=False,five=False)
        table[arm] = row
    return dict(width=w,case=case.seed,turn=advice,turned=turned,simulation=True,
                metric_authorized=False,adverse=gt0['clipped'] or gt0['hidden'],
                current_adverse=gt['clipped'] or gt['hidden'],trace=info,score=table)


def summary(rows):
    totals,causes = {},{}
    eligible = [r for r in rows if not r['adverse']]
    for key in ARMS:
        t = [r['score'][key] for r in eligible]
        totals[key] = {k:sum(v[k] for v in t) for k in ('model','sides','volume','five')}
        ref = [r['score']['local']['five'] for r in eligible]
        totals[key]['gain'] = sum(v['five'] and not b for v,b in zip(t,ref))
        totals[key]['loss'] = sum(not v['five'] and b for v,b in zip(t,ref))
        totals[key]['false'] = sum(r['score'][key]['model'] for r in rows
                                    if r['adverse'] or (key!='first' and r['current_adverse']))
    for branch in ('joint','pivot'):
        causes[branch] = dict(Counter(r['trace'][branch] for r in eligible))
    return dict(width=rows[0]['width'],full=len(eligible),adverse_count=len(rows)-len(eligible),
                totals=totals,causes=causes,peak_mib=trial.budget(),simulation=True)


def run():
    p = argparse.ArgumentParser()
    p.add_argument('--width',type=int,choices=tuple(FOCAL))
    p.add_argument('--cases',type=int,nargs='+',choices=[i.seed for i in cases()])
    p.add_argument('--drift-mm',type=int,default=0,choices=(0,25))
    args = p.parse_args()
    trial.start()
    for w in ((args.width,) if args.width else (640,1280)):
        rows = []
        for case in cases():
            if args.cases and case.seed not in args.cases:
                continue
            trial.budget()
            row = run_one(case,w,args.drift_mm)
            rows.append(row)
            print(json.dumps(row,allow_nan=False),flush=True)
            gc.collect()
        print(json.dumps(dict(drift_mm=args.drift_mm,**summary(rows)),allow_nan=False),flush=True)


if __name__=='__main__':
    run()
