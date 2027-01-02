"""Print-linked stereo bundle on *open E97 only*. Never establish identity.

Two passes are necessary to veto every optical candidate against the
original pixels of BOTH endpoints without holding multiple image bursts.
"""
from collections import Counter
from hashlib import sha256
from pathlib import Path
from time import perf_counter
import importlib.util
import re
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parents[1]/'v20_verify/seat_rigid'))
import small_job
if __name__ == '__main__':
    small_job.start()
sys.path.insert(0,str(HERE.parent/'support_fit'))
import predict as bench
from predict import d,lab,tr,room,need,measure,ungraded,np
from geometry_v11.v21 import guided, paired_outline
from geometry_v11.v20 import aimed
from geometry_v11.v20.registration import faces
from geometry_v11.v19 import burst_fast, cold_extra, support_cold_fast
from geometry_v11.optics import support

KIND = 'v21_two_outline_dev'
ARMS = ('refine','by_turn','by_print')


def directory(name):
    need(re.fullmatch('[a-z][a-z0-9_]{0,23}',name),'bad_label')
    root = d.ROOT/'.sim_out/v21/outline'/name
    need(root.resolve()==root,'alias')
    return root


def version():
    modules = {'paired_outline','guided','three_stop','transfer','next_view','assess',
               'support_fit','contour','gravity_profile'}
    need(all(not k.startswith('geometry_v11.v21.') or k.split('.')[2] in modules
             for k in sys.modules),'cross_import')
    prefix = 'software/host_pc/geometry_v11/v21/'
    pkg = d.ROOT/prefix
    paths = [*pkg.glob('*.py'),*[p for m in modules for p in (pkg/m).glob('*.py')],
             Path(bench.__file__), Path(__file__), bench.HERE/'score.py',
             Path(small_job.__file__),bench.V20/'center_ray/score_center.py']
    code = {k:v for k,v in lab.version().items() if not k.startswith(prefix)}
    code.update({p.relative_to(d.ROOT).as_posix():sha256(p.read_bytes()).hexdigest()
                 for p in paths})
    return code


def collect(models,cam):
    seen = set()
    found = {}
    reasons = Counter()
    for uid,frames in lab.exposures(models,cam,budget_check=room):
        keys = guided.signature(frames)
        need(keys.isdisjoint(seen),'reused_exposure')
        seen.update(keys)
        if 'dims' in models[uid]:
            ev = burst_fast.evidence(frames)
            scan = cold_extra.motion(frames)
            need(0.<=scan.score<=1.,'static_only')
            try:
                chart,meta = support.fit(ev,cam,scan.score,numeric=support_cold_fast)
                view = paired_outline.View.read(models[uid],cam,chart,meta['sigma_px'],ev)
                parts = guided.patches(frames,models[uid],cam)
                # The patches are only the compact reciprocal print descriptors.
                found[uid] = guided.Station(view.rig.seed.xyz,parts,view)
            except measure.NUMERIC as exc:
                reasons[str(exc)[:50]] += 1
            del ev
        need(d.digest(frames)==uid and ungraded(),'modified_capture')
        del frames
    need(len(seen)==27*16,'wrong_cohort')
    print('views',len(found),'failures',dict(reasons),room(),flush=True)
    return found


def choose(graph,cam):
    keys = list(graph)
    opt = {key:[] for key in keys}
    links = faces.links(list(graph.values()))
    for link in links:
        i,j = keys[link.i],keys[link.j]
        a,b = graph[i].snapshot,graph[j].snapshot
        if not np.array_equal(np.asarray(link.order)[a.order],b.order):
            continue
        if np.max(np.abs(np.log(a.shape/b.shape)))>np.log(1.08):
            continue
        turn = abs(aimed.delta(graph[i].corners,graph[j].corners,cam))
        if turn<10.:
            continue
        score = sum(p.tiles*p.quality for p in link.patches)
        # One direct link. No history smoothing or swapping partners after a veto.
        opt[i].append((turn,score,j))
        opt[j].append((turn,score,i))
    chosen = {}
    for i,candidates in opt.items():
        if candidates:
            chosen[i] = {name:max(candidates,key=lambda c:c[m])[2]
                         for m,name in enumerate(ARMS[1:])}
    print('print links / eligible links / unique views',
          len(links),sum(map(len,opt.values()))//2,len(chosen),flush=True)
    return chosen


def prepare(graph,chosen):
    plans = {}
    for uid,arms in chosen.items():
        for other in arms.values():
            key = tuple(sorted((uid,other)))
            if key in plans:
                continue
            try:
                pair,_ = paired_outline.fit(*(graph[k].snapshot for k in key))
                plans[key] = dict(zip(key,pair))
            except measure.NUMERIC as exc:
                plans[key] = str(exc)[:68] or 'bundle_rejected'
    print('proposals',len(plans),dict(Counter(
        'geometry' if isinstance(t,dict) else t for t in plans.values())),flush=True)
    return plans


def verify(models,cam,plans):
    checked = {}
    timing = []
    for uid,frames in lab.exposures(models,cam,budget_check=room):
        t = perf_counter()
        initial,st,base = tr.anchors(frames,dict(cam))
        need(base==models[uid],'changed_refine')
        for pair,poses in plans.items():
            if isinstance(poses,dict) and uid in pair:
                try:
                    box = poses[uid].model(cam)
                    expected = lab.duel_mv.validate(frames,st.chart,base,box,
                                                    st.evidence,st.proposal['method'])
                    need(expected==box,'changed_candidate')
                    checked[uid,pair] = box
                except measure.NUMERIC as exc:
                    checked[uid,pair] = str(exc)[:64] or 'missing_depth'
        timing.append(1000.*(perf_counter()-t))
        need(d.digest(frames)==uid and ungraded(),'modified_capture')
        del st,frames,initial
    return checked,np.percentile(timing,[50,90]).round(3).tolist()


def assemble(models,chosen,plans,checked):
    rows = {}
    for uid,base in models.items():
        row = dict(refine=base,decision={})
        for name in ARMS[1:]:
            selected,why = base,'no_eligible_link'
            if uid in chosen:
                other = chosen[uid][name]
                pair = tuple(sorted((uid,other)))
                if not isinstance(plans[pair],dict):
                    why = plans[pair]
                elif not isinstance(checked[other,pair],dict):
                    why = 'peer_veto'
                elif not isinstance(checked[uid,pair],dict):
                    why = checked[uid,pair]
                else:
                    selected,why = checked[uid,pair],'used'
            row[name] = selected
            row['decision'][name] = why
        rows[uid] = row
    return rows


def predict(label):
    need(np.__version__=='2.0.2' and not sys.flags.no_user_site and
         lab.native.connect() and ungraded(),'estimator_only')
    out = directory(label)
    need(not out.exists(),'new_run_name')
    source = version()
    models,cam = lab.reference()
    graph = collect(models,cam)
    chosen = choose(graph,cam)
    plans = prepare(graph,chosen)
    del graph
    checked,times = verify(models,cam,plans)
    rows = assemble(models,chosen,plans,checked)
    need(len(rows)==27 and lab.reference()==(models,cam) and
         ungraded() and version()==source,'changed_input')
    bench.reasons(rows,ARMS)
    out.mkdir(parents=True,exist_ok=False)
    bench.save(out/'predictions.json',dict(kind=KIND,inputs=216,prior=lab.PRIOR,source=source,
               arms=list(ARMS),rows=rows,peak=room(),times=times,**bench.FLAGS))


if __name__=='__main__':
    if len(sys.argv)==2:
        predict(sys.argv[1])
    elif len(sys.argv)==3 and sys.flags.no_user_site:
        spec = importlib.util.spec_from_file_location('outline_score',bench.HERE/'score.py')
        score = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(score)
        score.run(*sys.argv[1:],path=directory,source=version,arms=ARMS,kind=KIND)
    else:
        raise SystemExit('predict with label or grade with python -s and SHA-256')
