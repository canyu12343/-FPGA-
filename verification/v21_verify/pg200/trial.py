"""PG200 optical development experiment. Prints only synthetic numeric records."""
from time import perf_counter
from collections import Counter
import argparse
import gc
import json
import os

from camera import (np, cases, B_LONG, B_SHORT, FOCAL, LEVELS, burst, coverage)
import psutil

from geometry_v11 import measure
from geometry_v11.optics import native
from geometry_v11.v19 import acquire
from geometry_v11.v20 import hd


def budget():
    if psutil.virtual_memory().available < 1.7 * 1024 ** 3:
        raise SystemExit('postpone_low_ram')
    p = psutil.Process()
    mem = p.memory_info()
    peak = getattr(mem, 'peak_wset', mem.rss) / 1024 ** 2
    if peak >= 470.:
        raise SystemExit('postpone_high_peak')
    return round(peak, 2)


def start():
    if os.name == 'nt':
        psutil.Process().nice(psutil.BELOW_NORMAL_PRIORITY_CLASS)
    budget()
    if not native.connect():
        raise SystemExit('build_verified_native_rays_first')


def automatic(frames, camera):
    """Both branches see only images, D96 Q6, confidence and nominal optics."""
    if camera['width'] == 1280:
        model, audit = hd.reconstruct(frames, dict(camera))
        return model, audit['reason'], audit['timing_ms']
    if camera['width'] != 640 or camera['height'] != 480:
        raise ValueError('sensor_shape')
    six = {k: camera[k] for k in measure.PARAMS}
    trace = {}
    model = None
    reason = 'ok'
    try:
        state = acquire.cold(frames, six, trace=trace, uprights=False)
        fitted = acquire.reviewed(state, frames, 'refine').proposal
        model = measure.geometry(fitted['dims'], fitted['corners'], six, fitted.get('xyz'))
    except measure.NUMERIC as error:
        reason = str(error)[:80] or 'rejected'
    return model, reason, {k[:-3]: float(v) for k, v in trace.items() if k.endswith('_ms')}


def grade(model, truth, level):
    if model is None:
        return dict(model=False, sides=False, volume=False, five=False, errors=None)
    target = np.asarray(truth['dims'])
    true = np.r_[target, target.prod()/1000., truth['rig_range_mm']]
    est = np.r_[model['dims'], model['volume_cm3'], model['rig_range_mm']]
    if (true.shape != (5,) or est.shape != (5,) or not np.isfinite([true, est]).all()
            or min(true) <= 0. or min(est) <= 0. or level not in LEVELS.values()):
        raise ValueError('invalid_geometry')
    errors = 100. * (est / true - 1.)
    good = np.abs(est - true) * 100. < level * true
    return dict(model=True, sides=bool(good[:3].all()), volume=bool(good[:4].all()),
                five=bool(good.all()), errors=errors.round(4).tolist())


def sample(case, width, mode, baseline, solver=automatic):
    budget()
    t0 = perf_counter()
    frames, camera, truth = burst(case, width, mode, baseline)
    available = coverage(frames[-1])
    t1 = perf_counter()
    model, reason, trace = solver(frames, camera)
    elapsed = 1000.*(perf_counter()-t1)
    return dict(seed=case.seed, width=width, distance=case.distance, mode=mode,
                baseline=baseline, material=case.material, clipped=truth['clipped'],
                occluded=truth['hidden'], reason=reason, reliable_strong=available,
                generate_ms=round(1000.*(t1-t0), 3), solve_ms=round(elapsed, 3),
                stages={k: round(float(v), 3) for k, v in trace.items() if v is not None},
                **grade(model, truth, LEVELS[case.distance]))


def summary(rows):
    good = [row for row in rows if not row['clipped'] and not row['occluded']]
    negatives = [row for row in rows if row['clipped'] or row['occluded']]
    errors = [np.abs(r['errors']) for r in good if r['model']]
    return dict(width=rows[0]['width'], mode=rows[0]['mode'], baseline=rows[0]['baseline'],
                full_view=len(good), detected=sum(r['model'] for r in good),
                sides=sum(r['sides'] for r in good), volume=sum(r['volume'] for r in good),
                five=sum(r['five'] for r in good), adverse=len(negatives),
                adverse_models=sum(r['model'] for r in negatives),
                reasons=dict(Counter(r['reason'] for r in good if not r['model'])),
                model_p50_lwhvr=np.median(errors, axis=0).round(4).tolist() if errors else None,
                p50_solve_ms=round(float(np.median([r['solve_ms'] for r in rows])), 2),
                peak_mib=budget(), simulation=True, verified_hardware=False)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('mode', choices=('ideal', 'scatter', 'stereo'))
    parser.add_argument('--width', type=int, choices=tuple(FOCAL))
    parser.add_argument('--long-control', action='store_true')
    parser.add_argument('--one', action='store_true')
    args = parser.parse_args()
    start()
    for w in ([args.width] if args.width else FOCAL):
        results = []
        for case in (cases()[:1] if args.one else cases()):
            row = sample(case, w, args.mode, B_LONG if args.long_control else B_SHORT)
            print(json.dumps(row, allow_nan=False), flush=True)
            results.append(row)
            gc.collect()
        print(json.dumps(summary(results), allow_nan=False), flush=True)


if __name__ == '__main__':
    main()
