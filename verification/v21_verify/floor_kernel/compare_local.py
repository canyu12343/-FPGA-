"""Pair identical local acquisitions. This does not time a live frame pipeline."""
from collections import Counter
from pathlib import Path
import sys
from time import perf_counter
from types import SimpleNamespace

HERE = Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parents[1]/'v20_verify/seat_rigid'))
import small_job

if __name__ == '__main__':
    small_job.start()

sys.path.insert(0,str(HERE.parent/'support_fit'))
from predict import d,lab,room,need,measure,ungraded,tr,np
from geometry_v11.v19 import acquire
from geometry_v11.v20.reentry import cold_math, local, parallel_nomination as pn
from geometry_v11.v21.floor_kernel import provider


class Serial:
    """Same local lid and side proposals, no competing background estimators."""
    def __init__(self):
        self.kernels = cold_math.load()
        need(self.kernels is not None,'build_cold_math')

    def search(self, chart, nominee, ev, frames, probes, options, checkpoint, trace):
        inputs = (*ev.observed,*ev.eyes)
        lid = pn._compute('lid',chart,inputs,self.kernels,True,checkpoint)
        def combine(primary):
            return primary+pn._compute('rim',chart,inputs,self.kernels,True,checkpoint)
        sides = pn.solve.shot(lambda:pn.track_seed.pairs(
            nominee,ev,frames,probes=probes,checkpoint=checkpoint,partition=combine,
            full_face=options['full_face']))
        return lid,sides


class Audited:
    def __init__(self, engine):
        self.engine = engine
        self.used = False
        self.time_ms = 0.
        self.stats = None

    def fit(self,*args,**kwargs):
        start = perf_counter()
        self.used = True
        try:
            chart, self.stats = self.engine.fit(*args,**kwargs)
            return chart,self.stats
        finally:
            self.time_ms = (perf_counter()-start)*1000.


def one(frames,cam,worker,delegate):
    trace = {}
    record = Audited(delegate.ground)
    scope = SimpleNamespace(**{k:getattr(delegate,k) for k in local.__all__ if k!='ground'},
                                     ground=record)
    start = perf_counter()
    try:
        state = acquire.cold(frames,dict(cam),trace=trace,uprights=False,
                             temporal_guard=True,facet_slot=[],local=scope,
                             parallel=worker,nomination_math=worker.kernels)
        result = acquire.reviewed(state,frames,'refine')
        local.certify(state,result)
        box = tr.shape(result.proposal,cam)
    except measure.NUMERIC as exc:
        box = dict(reason=str(exc)[:72])
    elapsed = (perf_counter()-start)*1000.
    need(record.used and trace.get('ground_backend')=='native','missing_tile_provider')
    return box, record.stats, (record.time_ms,elapsed)


def run():
    need(not sys.flags.no_user_site and np.__version__=='2.0.2' and ungraded()
         and lab.native.connect(), 'estimator_only')
    prior,cam = lab.reference()
    worker = Serial()
    fast = provider.FasterGround().delegate()
    pairs = []
    reasons = Counter()
    seen = set()
    for uid,frames in lab.exposures(prior,cam,budget_check=room):
        room()
        order = (0,1) if len(seen)%2==0 else (1,0)
        data = {k:one(frames,cam,worker,(local,fast)[k]) for k in order}
        need(data[0][:2]==data[1][:2], 'decision_or_geometry_changed')
        need(uid==d.digest(frames) and uid not in seen and ungraded(), 'exposure_changed')
        reasons[data[0][0].get('reason','model')] += 1
        pairs.append([data[k][-1] for k in (0,1)])
        seen.add(uid)
        if len(seen)%9==0:
            print('matched',len(seen),flush=True)
        del frames,data
    need(seen==set(prior) and len(seen)==27 and ungraded() and
         lab.reference()==(prior,cam),'cohort_changed')
    p = np.array(pairs)
    print('paired',len(p),'outcomes',dict(reasons),'peak',room())
    for what,i in (('support',0),('cold',1)):
        a,b = p[:,:,i].T
        print(what,'old and new P50,P90 ms',np.percentile([a,b],[50,90],axis=1).T.round(3).tolist(),
              'faster',int((b<a).sum()),'paired median saving',round(float(np.median(a-b)),3),
              'ms by order',[round(float(np.median((a-b)[k::2])),3) for k in (0,1)])


if __name__=='__main__':
    run()
