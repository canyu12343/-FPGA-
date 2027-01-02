"""Isolated E97 replay. Compare the whole-frame policy, plus a vertical audit.

Always runs single-threaded in its own process, never import this in the
workstation. Temporary test instrumentation is undone before the next fit.
No physical labels or converted scene data are retained.
"""
import sys
from pathlib import Path
from time import perf_counter
from collections import Counter
from contextlib import nullcontext
from unittest.mock import patch

HERE = Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parents[1]/'v20_verify/seat_rigid'))
import small_job
if __name__ == '__main__':
    small_job.start()

sys.path.insert(0,str(HERE.parent/'support_fit'))
from predict import d,lab,room,need,measure,ungraded,tr,np
from geometry_v11.v19 import acquire, support_cold_fast
from geometry_v11.v20.reentry import stationary
from geometry_v11.v21 import epipolar, floor_kernel


def one(frames,cam,score):
    trace = {}
    inject = patch.object(support_cold_fast,'score',score) if score else nullcontext()
    with inject:
        begin = perf_counter()
        try:
            initial = acquire.cold(frames,dict(cam),trace=trace,uprights=False,
                                   temporal_guard=True,facet_slot=[])
            checked = acquire.reviewed(initial,frames,'refine')
            result = tr.shape(checked.proposal,cam)
        except measure.NUMERIC as exc:
            result = {'reason':str(exc)[:90] or 'refused'}
        total = 1000.*(perf_counter()-begin)
    need(trace.get('floor_observed') and 'floor_ms' in trace,'missing_measurement')
    return (result,trace['floor']), (trace['floor_ms'],total)


def rows_report(rows):
    print('row diagnostics',dict(Counter(z.status for z in rows)))
    accepted = [z for z in rows if z.shift is not None]
    if accepted:
        for name in ('shift','method_gap','scatter','residual_hold','tiles'):
            a = np.asarray([getattr(z,name) for z in accepted])
            print(name,'signed median / abs P90 / abs max',
                  round(float(np.median(a)),4),round(float(np.percentile(abs(a),90)),4),
                  round(float(abs(a).max()),4))


def run():
    need(not sys.flags.no_user_site and np.__version__=='2.0.2' and ungraded()
         and lab.native.connect(),'estimator_environment')
    records,cam = lab.reference()
    before = support_cold_fast.score
    fast = floor_kernel.prepare()
    rows, pairs, seen = [], [], set()
    for uid,frames in lab.exposures(records,cam,budget_check=room):
        room()
        need(stationary.measure_scope(frames)<=1.,'outside_whole_frame')
        order = (0,1) if len(seen)%2==0 else (1,0)
        compared = {k:one(frames,cam,(None,fast)[k]) for k in order}
        need(compared[0][0]==compared[1][0] and before is support_cold_fast.score,
             'different_outcome')
        need(compared[0][0][0]==records[uid], 'prior_mismatch')
        pairs.append([compared[k][1] for k in (0,1)])
        # Separate diagnostics run *after* both geometry calls. No output
        # is used to change any camera, raw frame, disparity or prediction.
        rows.append(epipolar.scan(frames[0],frames[-1]))
        need(uid==d.digest(frames) and uid not in seen and ungraded(),'corrupt_window')
        seen.add(uid)
        if len(seen)%9==0:
            print('confirmed',len(seen),flush=True)
        del frames,compared
    need(seen==set(records) and len(seen)==27 and ungraded()
         and lab.reference()==(records,cam),'wrong_cohort')
    print('same models / exceptions / matched',sum('dims' in b for b in records.values()),
          sum('reason' in b for b in records.values()),len(seen),room())
    p = np.asarray(pairs)
    for axis,name in enumerate(('support','total')):
        a,b = p[:,:,axis].T
        print(name,'old / new P50 P90',np.percentile([a,b],[50,90],axis=1).T.round(3).tolist(),
              'faster',int((b<a).sum()),'paired median ms',round(float(np.median(a-b)),3),
              'by order ms',[round(float(np.median((a-b)[k::2])),3) for k in (0,1)])
    rows_report(rows)


if __name__=='__main__':
    run()
