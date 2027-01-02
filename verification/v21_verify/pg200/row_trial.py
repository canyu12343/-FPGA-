"""Measure a shift on one scene and test an independent synthetic scene.

Diagnostic only. No recorded pixels, files or hardware. The applied row
translation is deliberately a second resampling on the *observed* right
image. It is never derived from the injected amount. The original Q6 is
never translated. A new instance of the matcher runs on the new gray pair.
"""
import argparse
import gc
import json
from collections import Counter

import trial
from camera import B_SHORT, Case, FOCAL, LEVELS, cv2, eye_pair, np, optics, package, stereo
from geometry_v11.v21 import assess, epipolar


def stations():
    # Six new full scenes, two adverse examples. Fixed before collection.
    # Train exposures come from different printed targets at a different range.
    return (
        (.375,Case(225,500,(167.,84.,108.),-34.,27.)),
        (-.25,Case(226,1000,(279.,140.,170.),18.,21.)),
        (-.375,Case(227,2000,(351.,170.,204.),-39.,16.)),
        (.25,Case(228,3000,(425.,204.,303.),32.,12.)),
        (.5,Case(229,1000,(184.,63.,124.),-42.,22.,'white')),
        (0.,Case(230,2000,(318.,198.,215.),28.,17.)),
        (.375,Case(231,1000,(270.,139.,167.),24.,20.,occluded=True)),
        (-.375,Case(232,500,(350.,156.,207.),42.,26.,offset=(-21.,0.))),
    )


def shift(eyes,dy):
    l,r = eyes
    if dy==0.:
        return l,r
    h,w = r.shape
    right = cv2.warpAffine(r,np.array([[1.,0.,0.],[0.,1.,dy]]),(w,h),
                           flags=cv2.INTER_CUBIC,borderMode=cv2.BORDER_REFLECT101)
    return l,right


def observed(case,w,dy):
    obs,gt = optics(case,w,B_SHORT)
    target = dict(dims=tuple(gt['dims']),rig_range_mm=float(gt['rig_range_mm']),
                  clipped=bool(gt['clipped']),hidden=bool(case.occluded))
    return shift(obs['eyes'],dy), obs['cam'], target


def exposure(eyes,seed,t,correction=0.):
    lr = shift(eye_pair(eyes,seed,t),correction)
    return package(lr,*stereo(lr))


def commissioning(eyes,seed):
    a,b = (exposure(eyes,seed,t) for t in (0,7))
    audit = epipolar.scan(a,b)
    delta = -audit.shift if audit.review else 0.
    return delta,audit


def solve(eyes,cam,seed,correction):
    packet = tuple(exposure(eyes,seed,t,correction) for t in range(8))
    _,box,info = assess.evaluate(packet,cam)
    return box,info['reason']


def run_one(sample,w):
    dy,case = sample
    trial.budget()
    # Use no known size, imprint, optical template or pose information for
    # the row check. Freeze its response before measuring the second target.
    prior = Case(case.seed+700,1500,(322.,186.,222.),34.,18.)
    initial,_,_ = observed(prior,w,dy)
    turn,audit = commissioning(initial,prior.seed)
    del initial
    eyes,cam,expected = observed(case,w,dy)
    before = solve(eyes,cam,case.seed,0.)
    after = solve(eyes,cam,case.seed,turn) if turn else before
    row = dict(case=case.seed,width=w,added=dy,estimate=audit.shift,status=audit.status,
               held=audit.residual_hold,mode='new_fixture',simulation=True,metric_authorized=False,
               clipped=expected['clipped'],occluded=expected['hidden'])
    for arm,(box,reason) in (('before',before),('after',after)):
        row[arm]=dict(reason=reason,**trial.grade(box,expected,LEVELS[case.distance]))
    return row


def summary(cases):
    complete = [r for r in cases if not (r['clipped'] or r['occluded'])]
    adverse = [r for r in cases if r['clipped'] or r['occluded']]
    errors = [abs(r['estimate']-r['added']) for r in cases if r['estimate'] is not None]
    arms = {}
    for name in ('before','after'):
        arms[name]=dict(adverse_models=sum(r[name]['model'] for r in adverse),
                        **{k:sum(r[name][k] for r in complete)
                           for k in ('model','sides','volume','five')})
    return dict(width=cases[0]['width'],results=arms,full_view=len(complete),adverse=len(adverse),
                counts=dict(Counter(r['status'] for r in cases)),estimated=len(errors),
                estimated_max_abs_px=float(max(errors)) if errors else None,
                gained=sum(r['after']['five'] and not r['before']['five'] for r in complete),
                lost=sum(r['before']['five'] and not r['after']['five'] for r in complete),
                peak_mib=trial.budget(),simulation=True,metric_authorized=False)


if __name__=='__main__':
    p = argparse.ArgumentParser()
    p.add_argument('--width',type=int,choices=tuple(FOCAL))
    args = p.parse_args()
    trial.start()
    for w in ((args.width,) if args.width else (1280,640)):
        batch = []
        for sample in stations():
            r = run_one(sample,w)
            batch.append(r)
            print(json.dumps(r,allow_nan=False),flush=True)
            gc.collect()
        print(json.dumps(summary(batch),allow_nan=False),flush=True)
