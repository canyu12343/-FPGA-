"""Test gravity-aligned nominations on exactly the same optical inputs as trial."""
import argparse
import json
import gc
from time import perf_counter

import trial
from trial import (B_SHORT, cases, FOCAL, measure, np, budget, start,
                   sample, summary)
from geometry_v11 import burst
from geometry_v11.optics import support, native
from geometry_v11.v20 import hd_evidence
from geometry_v11.v21 import gravity_profile


def observation(frames, cam):
    if cam['width'] == 1280:
        hd_evidence.validate(frames)
        ev = hd_evidence.evidence(frames, {})
        chart, meta = hd_evidence.floor(ev, cam)
    else:
        movement = burst.check([(f['raw_left'].copy(), f['raw_right'].copy()) for f in frames])
        ev = native.Evidence(frames)
        chart, meta = support.fit(ev, cam, movement)
    return chart, meta, ev


def detector(frames, cam):
    t = perf_counter()
    trace = {}
    try:
        chart, meta, ev = observation(frames, cam)
        trace['floor'] = (perf_counter()-t)*1000.
        trace['scatter_px'] = meta['sigma_px']
        t = perf_counter()
        proposal = gravity_profile.propose(cam, chart.n, chart.h, meta['sigma_px'], *ev.observed)
        trace['fit'] = (perf_counter()-t)*1000.
        trace.update(proposal.score)
        model = proposal.inspect().model(cam)
        return model, 'proposal', trace
    except measure.NUMERIC as e:
        return None, str(e)[:75] or 'refused', trace


def run(solver=detector):
    p = argparse.ArgumentParser()
    p.add_argument('mode', choices=('ideal', 'scatter', 'stereo'))
    p.add_argument('--width', type=int, choices=tuple(FOCAL))
    p.add_argument('--one', action='store_true')
    args = p.parse_args()
    start()
    for w in ([args.width] if args.width else FOCAL):
        results = []
        for case in (cases()[:1] if args.one else cases()):
            row = sample(case, w, args.mode, B_SHORT, solver)
            row['nomination_only'] = True
            print(json.dumps(row, allow_nan=False), flush=True)
            results.append(row)
            gc.collect()
        print(json.dumps(dict(summary(results), nomination_only=True), allow_nan=False), flush=True)


if __name__ == '__main__':
    run()
