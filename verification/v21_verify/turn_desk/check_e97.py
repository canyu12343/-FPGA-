"""E97 has eight frames only. Verify the handoff, never manufacture votes."""
from collections import Counter
from pathlib import Path
import importlib.util
import sys
from time import perf_counter


def run():
    here = Path(__file__).resolve().parent
    cold = here.parent/'quick_cold/compare.py'
    spec = importlib.util.spec_from_file_location('quick_replay',cold)
    target = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(target)
    target.reserve()
    sys.path.insert(0,str(here.parent/'support_fit'))
    from predict import d,lab,room,need,ungraded,tr,np
    from geometry_v11.v21 import turn_desk as t,quick_cold,still_kernel
    from geometry_v11.v20.reentry import stationary
    need(np.__version__=='2.0.2' and lab.native.connect() and ungraded(),'environment')
    records,cam = lab.reference()
    camera = dict(cam,width=640,height=480)
    total = Counter()
    speed = []
    seen = set()
    score_diff = 0.
    with quick_cold.Session() as session:
        work = t.search.stationary_vga(session)
        for uid,frames in lab.exposures(records,cam,budget_check=room):
            need(stationary.measure_scope(frames)<=1.,'not_stationary')
            captured = []
            def observe(buffer,params):
                need(d.digest(buffer)==uid,'incorrect_copy')
                cand = work(buffer,params)
                verified = tr.shape(cand.seed,cam)
                need(verified==records[uid],'changed_seed')
                captured.append(True)
                return cand
            for f in frames[1:]:
                ref = t.reference(frames[0],f)
                fast = still_kernel.compare(frames[0],f)
                score_diff = max(score_diff,*[abs(a-b) for a,b in zip(ref,fast)])
                need((np.asarray(ref)<=1.).tolist()==(np.asarray(fast)<=1.).tolist(),
                     'motion_changed')
                total['comparisons'] += 2
            with t.Desk(camera,estimator=observe,compare=still_kernel.compare) as desk:
                for k,frame in enumerate(frames):
                    start = perf_counter()
                    event = desk.push(k,frame,camera,epoch=1)
                    speed.append(1000.*(perf_counter()-start))
                    need(event['current'] is None and not desk.records(),'fabricated_vote')
                if event['state']=='solving':
                    desk.drain_for_test()
                    # Only a diagnostic of the submitted search. Never advance
                    # the desk on frames already used to obtain the result.
                    raw = desk._job.result()
                    if raw['model'] is not None:
                        need(captured==[True] and 'dims' in records[uid],'unexpected_model')
                        total['matching_candidates'] += 1
                    else:
                        total['veto:'+raw['reason']] += 1
                else:
                    total['incomplete:'+event['reason']] += 1
                need(not desk.lost()['current'] and not desk.records(),'stale_history')
            need(d.digest(frames)==uid and uid not in seen and ungraded(),'replay_error')
            need(not any(memoryview(session._buf).cast('B')),'slot_not_wiped')
            seen.add(uid)
            del frames
            if len(seen)%9==0:
                print('checked',len(seen),room(),flush=True)
    need(len(seen)==27 and seen==set(records) and lab.reference()==(records,cam)
         and ungraded(),'integrity')
    print('first eight only',dict(total),'max optical difference',score_diff,
          'ingress P50/P95/max ms',np.percentile(speed,[50,95,100]).round(3).tolist(),
          'current decisions',0,room())


if __name__=='__main__':
    run()
