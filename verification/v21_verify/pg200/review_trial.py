"""Run matched proposals and independent pose reviews on the same synthetic bursts."""
import argparse
import gc
import json

from camera import (B_SHORT, Case, FOCAL, LEVELS, burst, cases, coverage,
                    cv2, eye_pair, np, optics, package, stereo)
import trial
from geometry_v11.v21 import assess


def shifted(case, w):
    """All scene parameters except imaging effects match the development fixture.

    A right-image residual vertical offset of 0.35 px, photometric mismatch,
    and extra blur are stress inputs, not estimates from board image data.
    Geometry and visibility masks are unavailable to the matcher.
    """
    obs, target = optics(case,w,B_SHORT)
    truth = dict(dims=tuple(target['dims']), rig_range_mm=float(target['rig_range_mm']),
                 clipped=bool(target['clipped']), hidden=bool(case.occluded))
    cam, pair = obs['cam'], obs['eyes']
    del obs, target
    x,y = np.meshgrid(np.arange(w,dtype='f4'),np.arange(cam['height'],dtype='f4'))
    r = cv2.remap(pair[1], x, y+.35, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT101)
    r = np.clip(np.rint(r.astype('f4')*.92+4.),0,255).astype('u1')
    pair = tuple(cv2.GaussianBlur(a, (5,5),.62) for a in (pair[0],r))
    frames = []
    for t in range(8):
        lr = eye_pair(pair, case.seed, t)
        frames.append(package(lr, *stereo(lr)))
    return tuple(frames), cam, truth


def record(case, w, setting, compare):
    trial.budget()
    frames, cam, truth = (shifted(case,w) if setting == 'shifted'
                          else burst(case,w,setting))
    # Never send the grading object or sensor mode to an estimator.
    first, final, audit = assess.evaluate(frames,cam)
    result = {'candidate':first, 'observed':final}
    reason = dict.fromkeys(result,audit['reason'])
    if compare:
        result['previous'],reason['previous'],_ = trial.automatic(frames,cam)
    ok = coverage(frames[-1])
    row = dict(seed=case.seed, width=w, mode=setting, baseline=B_SHORT, distance=case.distance,
               clipped=truth['clipped'], occluded=truth['hidden'], strong=ok[-1],
               solve_ms=round(audit['total_ms'],2))
    rows = {k:dict(row,reason=reason[k],**trial.grade(m,truth,LEVELS[case.distance]))
            for k,m in result.items()}
    return rows,audit


def run():
    par = argparse.ArgumentParser()
    par.add_argument('mode',choices=('ideal','scatter','stereo','shifted'))
    par.add_argument('--compare',action='store_true')
    par.add_argument('--width',type=int,choices=tuple(FOCAL))
    par.add_argument('--one',action='store_true')
    args = par.parse_args()
    trial.start()
    for w in ([args.width] if args.width else FOCAL):
        by_arm = {}
        for case in (cases()[:1] if args.one else cases()):
            rows, audit = record(case,w,args.mode,args.compare)
            for k,r in rows.items():
                by_arm.setdefault(k,[]).append(r)
            print(json.dumps(dict(case=case.seed,width=w,
                        err={k:r['errors'] for k,r in rows.items()},
                        audit=audit),allow_nan=False),flush=True)
            gc.collect()
        for k,col in by_arm.items():
            s = trial.summary(col)
            if k != 'observed':
                s.pop('p50_solve_ms')
            print(json.dumps(dict(s,arm=k,metric_authorized=False),allow_nan=False),flush=True)


if __name__ == '__main__':
    run()
