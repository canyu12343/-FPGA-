"""Paired E97 comparison, no scored labels or hand-entered distances in fitting."""
import importlib.util
import re
import sys
from hashlib import sha256
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parents[1]/'v20_verify/seat_rigid'))
import small_job

if __name__ == '__main__':
    small_job.start()

sys.path.insert(0,str(HERE.parent/'three_stop'))
import forecast as parent
from forecast import bench, room, np, lab, tr, d, need, ungraded, triangles
from geometry_v11.v21 import rigidity

ARMS = ('refine',*rigidity.ARMS)
KIND = 'v21_volume_link'


def directory(name):
    need(re.fullmatch('[a-z][a-z0-9_]{0,23}',name), 'bad_label')
    root = d.ROOT/'.sim_out/v21/rigidity'/name
    need(root.resolve()==root,'aliased_output')
    return root


def source():
    allowed = {'support_fit','transfer','three_stop','rigidity'}
    need(all(not k.startswith('geometry_v11.v21.') or k.split('.')[2] in allowed
             for k in sys.modules), 'cross_import')
    prefix = 'software/host_pc/geometry_v11/v21/'
    pkg = d.ROOT/prefix
    paths = [*pkg.glob('*.py'), *[p for m in allowed for p in (pkg/m).glob('*.py')],
             Path(bench.__file__),Path(parent.__file__),bench.HERE/'score.py',
             Path(small_job.__file__),Path(__file__),bench.V20/'center_ray/score_center.py']
    code = {k:v for k,v in lab.version().items() if not k.startswith(prefix)}
    code.update({p.relative_to(d.ROOT).as_posix():sha256(p.read_bytes()).hexdigest()
                 for p in paths})
    return code


def predict(name):
    root = directory(name)
    need(not root.exists() and np.__version__=='2.0.2' and not sys.flags.no_user_site
         and lab.native.connect() and ungraded() and 'score_center' not in sys.modules,
         'fresh_predictor_required')
    models,cam = lab.reference()
    method = source()
    graph = parent.edges(models)
    views = parent.collect(models,cam,graph)
    rows,speed = {},[]
    for uid,frames in lab.exposures(models,cam,budget_check=room):
        old = models[uid]
        if triangles(uid,graph):
            initial,state,anchor = tr.anchors(frames,dict(cam))
            need(anchor==old and state is not None,'anchor_mismatch')

            def run(base,st,intrinsic):
                return rigidity.linked(uid,graph,views,base,intrinsic,*st.evidence.observed)

            row = bench.one(frames,state,old,cam,ARMS[1:],run)
            speed.append((row['elapsed_ms'],row['gate_ms']))
            del initial,state
        else:
            row = {k:old for k in ARMS}
            reason = 'no_cycle' if 'dims' in old else 'no_seed'
            row.update(decision=dict.fromkeys(ARMS[1:],reason),report={})
        need(d.digest(frames)==uid and uid not in rows and ungraded(),'exposure_changed')
        rows[uid] = row
        del frames
    need(len(rows)==27 and lab.reference()==(models,cam) and parent.edges(models)==graph
         and source()==method and ungraded() and speed,'changed_run')
    bench.reasons(rows,ARMS)
    times = np.percentile(speed,[50,90],axis=0).round(3).tolist()
    peak = room()
    print('P50/P90 ms on cycles, all candidates and checks',times,peak)
    root.mkdir(parents=True,exist_ok=False)
    bench.save(root/'predictions.json',dict(kind=KIND,inputs=216,prior=lab.PRIOR,
               source=method,arms=list(ARMS),rows=rows,peak=peak,times=times,**bench.FLAGS))


if __name__=='__main__':
    if len(sys.argv)==2:
        predict(sys.argv[1])
    elif len(sys.argv)==3 and sys.flags.no_user_site:
        spec = importlib.util.spec_from_file_location('strip_summary',bench.HERE/'score.py')
        score = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(score)
        score.run(*sys.argv[1:],path=directory,source=source,kind=KIND,arms=ARMS)
    else:
        raise SystemExit('predict with new run name, grade in python -s with SHA-256')
