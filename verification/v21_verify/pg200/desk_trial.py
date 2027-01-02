"""Trace advisory behaviour on real stereo matching of synthetic moving poses.

The matcher is upstream of the replay clock. This is not a throughput test.
No output from the state machine can affect the grade except the current model.
"""
import argparse
import gc
import json
from time import perf_counter

import trial
from camera import (B_SHORT, FOCAL, LEVELS, analytical, cases, eye_pair, np,
                    optics, package, stereo)
from geometry_v11.v21 import turn_desk
from virtual_rig.geometry import default_camera


def shots(case,width,profile,index,count=10):
    obs,truth = optics(case,width,B_SHORT)
    eyes,cam = obs['eyes'],obs['cam']
    hidden = truth['masks']['half_occluded_left'] if profile=='ideal' else None
    disp = truth['disp_true_px'] if profile=='ideal' else None
    target = dict(dims=tuple(truth['dims']),rig_range_mm=float(truth['rig_range_mm']),
                  clipped=bool(truth['clipped']),hidden=bool(case.occluded))
    del obs,truth
    for k in range(count):
        # Keep the first eight exposures identical to guided_trial. The new
        # challenge images use a disjoint random key and their own matcher.
        pair = eye_pair(eyes,case.seed+99000*index+77111*(k//8),k%8)
        q,c = (stereo(pair) if profile=='stereo' else
               analytical(pair[0],disp,hidden,case,'ideal',k))
        yield package(pair,q,c),cam,target


def alone(case,w,profile,method=turn_desk.reference):
    events = []
    grades = []
    serial = 0
    clock = []
    def feed(desk,shot):
        nonlocal serial
        serial += 1
        f,cam,_ = shot
        start = perf_counter()
        event = desk.push(serial,f,cam,epoch=1)
        clock.append((perf_counter()-start)*1000.)
        assert not event['metric_authorized'] and event['advisory_only']
        assert event['serial']==serial
        if event['current']:
            assert event['votes']>=event['required'] and event['current']['frame']==serial
        if not events or events[-1][1:3]!=[event['state'],event['reason']]:
            events.append([serial,event['state'],event['reason'],event['count']])
        return event

    def station(desk,item,index):
        result = None
        for shot in shots(item,w,profile,index,count=11):
            result = feed(desk,shot)
            if result['state']=='solving':
                desk.drain_for_test()
            gt = shot[-1]
        grades.append((result['current'],gt))
        return result

    trial.budget()
    with turn_desk.Desk(default_camera(width=w,fx=FOCAL[w],fy=FOCAL[w],baseline_mm=B_SHORT,d_cx=0.),compare=method) as desk:
        first = station(desk,case,0)
        action = first['action']
        item = case
        if action:
            angle = action['delta_deg']+np.random.default_rng([case.seed,411]).uniform(-2.5,2.5)
            # One intermediate optical pose before the operator lets go.
            travel = next(shots(case.rotate(.5*angle),w,profile,777,1))
            motion = feed(desk,travel)
            assert not motion['current'],'stale_on_turn'
            item = case.rotate(angle)
            station(desk,item,1)
        available = desk.records()
        lost = desk.lost()
        assert not lost['current'] and desk.records()==available
        events.append([serial,'timeout',lost['reason'],lost['count']])
        serial += 2
        # Same scene, new photons. No carry-over of corners, approval or command.
        station(desk,item,2)
        history = [(r.source,r.checked,r.follow) for r in desk.records()]
        total,attempts = desk.committed,desk.attempts
    outcome = [trial.grade(model,gt,LEVELS[case.distance]) for model,gt in grades]
    return dict(case=case.seed,width=w,simulation=True,profile=profile,metric_authorized=False,
                events=events,advice=action,submissions=attempts,total=total,
                history=history,outcome=outcome,peak=trial.budget(),
                submit_ms=np.round(np.percentile(clock,[50,95]),3).tolist())


def run():
    parser = argparse.ArgumentParser()
    parser.add_argument('--width',type=int,choices=tuple(FOCAL),default=640)
    parser.add_argument('--cases',type=int,nargs='+',choices=[c.seed for c in cases()],default=[21])
    parser.add_argument('--profile',choices=('ideal','stereo'),default='stereo')
    parser.add_argument('--native',action='store_true')
    args = parser.parse_args()
    trial.start()
    check = turn_desk.reference
    if args.native:
        from geometry_v11.v21 import still_kernel
        check = still_kernel.compare
    for item in cases():
        if item.seed in args.cases:
            print(json.dumps(alone(item,args.width,args.profile,check),allow_nan=False),flush=True)
            gc.collect()


if __name__=='__main__':
    run()
