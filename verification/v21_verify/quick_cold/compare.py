"""Compare the same 27 open E97 bursts in AB/BA order, no evaluator or truth."""
from pathlib import Path
from time import perf_counter
import sys
import importlib.util

HERE = Path(__file__).resolve().parent
_spec = importlib.util.spec_from_file_location('paired_bench',HERE.parent/'paired_cold/compare.py')
_bench = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_bench)
reserve = _bench.reserve


def run():
    import psutil
    args = sys.argv[1:]
    if args not in ([],['--split']):
        raise SystemExit('compare.py [--split]')
    allowed = psutil.Process().cpu_affinity()
    reserve()
    if args:
        # A fixed alternative pair for this machine. Only this private job.
        # Do not guess P/E type from a core number or change priorities.
        if not {0,2}.issubset(allowed):
            raise SystemExit('fixed CPU pair unavailable')
        psutil.Process().cpu_affinity([0,2])
    print('cpu ids',psutil.Process().cpu_affinity(),flush=True)
    sys.path.insert(0,str(HERE.parent/'support_fit'))
    from predict import d, lab, room, need, measure, ungraded, tr, np
    from geometry_v11.v19 import acquire
    from geometry_v11.v20.reentry import stationary
    from geometry_v11.v21 import quick_cold

    def once(session,frames):
        trace = {}
        start = perf_counter()
        try:
            if session is None:
                state = acquire.cold(frames,dict(cam),trace=trace,uprights=False,
                                     temporal_guard=True,facet_slot=[])
            else:
                state = session.cold(frames,dict(cam),trace=trace)
            checked = acquire.reviewed(state,frames,'refine')
            verdict = tr.shape(checked.proposal,cam)
        except measure.NUMERIC as exc:
            verdict = dict(reason=str(exc)[:90] or 'refused')
        elapsed = 1000.*(perf_counter()-start)
        need(trace.get('floor_observed') and 'lid' in trace and 'sides' in trace,
             'incomplete_search')
        comparable = ('floor','floor_observed','motion','motion_backend','evidence_backend',
                      'source','lid','sides','half_check','review','review_half_check')
        timing = [trace['evidence_ms'],trace['floor_ms'],trace['lid_ms'],trace['sides_ms'],
                  trace.get('confirm_ms',0.),trace.get('review_ms',0.),elapsed]
        return (verdict,{k:trace.get(k) for k in comparable}),timing

    need(np.__version__=='2.0.2' and ungraded() and lab.native.connect(),'wrong_runtime')
    records,cam = lab.reference()
    start = perf_counter()
    timings,seen,valid = [],set(),[]
    with quick_cold.Session() as session:
        print('helper ready ms',round((perf_counter()-start)*1000.,2),room(),flush=True)
        for uid,frames in lab.exposures(records,cam,budget_check=room):
            room()
            need(stationary.measure_scope(frames)<=1.,'not_stationary')
            order = (0,1) if len(seen)%2==0 else (1,0)
            pair = {k:once((None,session)[k],frames) for k in order}
            original,fast = [pair[i][0] for i in (0,1)]
            need(original[0]==records[uid],'historical_mismatch')
            for k in original[1]:
                need(original[1][k]==fast[1][k],'different_'+k)
            need(original[0]==fast[0],'different_result')
            need(uid==d.digest(frames) and uid not in seen and ungraded(),'repeat_or_changed')
            need(not any(memoryview(session._buf).cast('B')),'unwiped_slot')
            timings.append([pair[k][1] for k in (0,1)])
            valid.append('dims' in original[0])
            seen.add(uid)
            if len(seen)%9==0:
                print('matched',len(seen),room(),flush=True)
            del frames,pair
    need(seen==set(records) and len(seen)==27 and ungraded() and
         lab.reference()==(records,cam),'cohort_mismatch')
    print('exact',sum('dims' in item for item in records.values()),'models',
          sum('reason' in item for item in records.values()),'refused',room())
    values = np.asarray(timings)
    for i,key in enumerate(('evidence','floor','lid','sides','confirm','review','total')):
        a,b = values[:,:,i].T
        print(key,'P50/P90',np.percentile([a,b],[50,90],axis=1).T.round(3).tolist(),
              'faster',int((b<a).sum()),'paired median',round(float(np.median(a-b)),3),
              'by order',[round(float(np.median((a-b)[k::2])),3) for k in (0,1)])
    print('total <=500ms',np.sum(values[:,:,-1]<=500.,axis=0).tolist())
    for group in (True,False):
        rows = values[np.asarray(valid)==group]
        a,b = rows[:,:,-1].T
        print('models' if group else 'refusals',len(a),
              'P50/P90',np.percentile([a,b],[50,90],axis=1).T.round(3).tolist(),
              'faster',int((b<a).sum()),'<=500ms',np.sum(rows[:,:,-1]<=500.,axis=0).tolist())
        print('stage medians',np.median(rows,axis=0).round(2).tolist())


if __name__=='__main__':
    run()
