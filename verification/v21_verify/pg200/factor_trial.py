"""Predefined optical interventions. Synthetic only; no parameter search."""
import argparse
import gc
import json

from camera import B_SHORT, FOCAL, LEVELS, cases, cv2, eye_pair, np, optics, package, stereo
import trial
from geometry_v11.v21 import assess

CONDITIONS = ('vertical', 'exposure', 'blur')


def sensor(eyes, condition):
    """Exactly one of the three imaging effects of the combined test."""
    l, r = eyes
    if condition == 'vertical':
        h,w = r.shape
        x,y = np.meshgrid(np.arange(w,dtype='f4'), np.arange(h,dtype='f4'))
        return l, cv2.remap(r,x,y+.35,cv2.INTER_LINEAR,borderMode=cv2.BORDER_REFLECT101)
    if condition == 'exposure':
        return l, np.clip(np.rint(r.astype('f4')*.92+4.),0,255).astype('u1')
    if condition == 'blur':
        return tuple(cv2.GaussianBlur(a,(5,5),.62) for a in eyes)
    raise ValueError('unsupported_effect')


def solve(pair, cam, seed):
    frames = []
    for t in range(8):
        lr = eye_pair(pair,seed,t)
        frames.append(package(lr,*stereo(lr)))
    _, model, audit = assess.evaluate(frames,cam)
    return model,audit


def compare(case, width):
    obs, ground = optics(case,width,B_SHORT)
    target = dict(dims=tuple(ground['dims']), rig_range_mm=float(ground['rig_range_mm']),
                  clipped=bool(ground['clipped']), hidden=bool(case.occluded))
    eyes,cam = obs['eyes'],obs['cam']
    del obs, ground
    for setting in CONDITIONS:
        trial.budget()
        model, audit = solve(sensor(eyes,setting),cam,case.seed)
        yield dict(seed=case.seed,width=width,mode=setting,baseline=B_SHORT,
                   clipped=target['clipped'],occluded=target['hidden'],
                   distance=case.distance,solve_ms=round(audit['total_ms'],2),
                   reason=audit['reason'],**trial.grade(model,target,LEVELS[case.distance]))


def run():
    ap = argparse.ArgumentParser()
    ap.add_argument('--width',choices=tuple(FOCAL),type=int)
    args = ap.parse_args()
    trial.start()
    for width in ((args.width,) if args.width else (1280,640)):
        result = {s:[] for s in CONDITIONS}
        for case in cases():
            for row in compare(case,width):
                result[row['mode']].append(row)
                print(json.dumps(row,allow_nan=False),flush=True)
            gc.collect()
        for records in result.values():
            print(json.dumps(dict(trial.summary(records),metric_authorized=False),
                             allow_nan=False),flush=True)


if __name__=='__main__':
    run()
