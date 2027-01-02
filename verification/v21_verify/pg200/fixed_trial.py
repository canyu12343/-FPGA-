"""Short-baseline optical reference. One independently rendered empty station."""
import argparse
import gc
import json

import trial
from camera import cases, B_SHORT, FOCAL, LEVELS, burst, eye_pair
from virtual_rig.empty import empty_pair
from geometry_v11.v21 import fixed_site


def empty(case,w):
    f = FOCAL[w]
    a,b = empty_pair(case.seed,width=w,distance_mm=case.distance,yaw_deg=case.yaw,
                   dims_mm=case.dims,material=case.material,pitch_deg=case.pitch,
                   aim_offset_deg=case.offset,occlusion=case.occluded,
                   baseline_mm=B_SHORT,fx=f,fy=f,d_cx=0.,q6_noise=False,
                   sensor_noise_std=0.,plane_angle_noise_deg=0.,plane_h_noise_mm=0.,
                   aa_samples=2)
    return eye_pair((a,b), case.seed+15000, 0)


def run_one(case,w):
    trial.budget()
    prior = empty(case,w)
    frames,cam,target = burst(case,w,'stereo')
    _,box,trace = fixed_site.evaluate(frames,cam,empty=prior)
    return dict(case=case.seed, width=w, mode='empty', baseline=B_SHORT, simulation=True,
                distance=case.distance, metric_authorized=False, reason=trace['reason'],
                proposed='xywh' in trace, solve_ms=round(trace['total_ms'],2),
                clipped=target['clipped'], occluded=target['hidden'],
                **trial.grade(box,target,LEVELS[case.distance]))


def run():
    p = argparse.ArgumentParser()
    p.add_argument('--width',type=int,choices=tuple(FOCAL))
    args = p.parse_args()
    trial.start()
    for w in ((args.width,) if args.width else (640,1280)):
        batch = []
        for c in cases():
            item = run_one(c,w)
            print(json.dumps(item,allow_nan=False),flush=True)
            batch.append(item)
            gc.collect()
        result = trial.summary(batch)
        result['proposed'] = sum(x['proposed'] for x in batch if not (x['occluded'] or x['clipped']))
        result['metric_authorized'] = False
        print(json.dumps(result,allow_nan=False),flush=True)


if __name__ == '__main__':
    run()
