"""One anonymous development roll. No user path, labels or post-hoc selection."""
from collections import Counter
from hashlib import sha256
from pathlib import Path
import re
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]/'v20_verify/seat_rigid'))
import small_job

if __name__ == '__main__':
    small_job.start()

sys.path.insert(0, str(HERE.parent/'support_fit'))
import predict as bench
from predict import lab, room, np, d, need, ungraded
from geometry_v11.v21 import normal_support as solver
sys.path.insert(0,str(HERE.parent/'three_stop'))
import forecast as reference
from geometry_v11.v20.triad import triangles

ARMS = ('refine', *solver.ARMS)
KIND = 'v21_normal_support'


def directory(name):
    need(re.fullmatch('[a-z][a-z0-9_]{0,23}', name), 'bad_label')
    out = d.ROOT/'.sim_out/v21/normal_support'/name
    need(out.resolve() == out, 'aliased_output')
    return out


def bindings():
    allowed = {'support_fit', 'transfer','contour','three_stop','normal_support'}
    need(all(not k.startswith('geometry_v11.v21.') or k.split('.')[2] in allowed
             for k in sys.modules), 'cross_import')
    prefix = 'software/host_pc/geometry_v11/v21/'
    code = {k: v for k, v in lab.version().items() if not k.startswith(prefix)}
    pkg = Path(solver.__file__).parent.parent
    files = [*pkg.glob('*.py'), *[p for m in allowed for p in (pkg/m).glob('*.py')],
             Path(bench.__file__), Path(bench.__file__).with_name('score.py'),
             Path(__file__), Path(reference.__file__), Path(small_job.__file__),
             bench.V20/'center_ray/score_center.py']
    code.update({p.relative_to(d.ROOT).as_posix(): sha256(p.read_bytes()).hexdigest()
                 for p in files})
    return code


def run(label):
    need(not directory(label).exists() and np.__version__=='2.0.2' and not sys.flags.no_user_site
         and lab.native.connect() and ungraded(),'wrong_environment')
    version = bindings()
    models,cam = lab.reference()
    graph = reference.edges(models)
    views = {}
    for uid,frames in lab.exposures(models,cam,budget_check=room):
        if triangles(uid,graph):
            ev = lab.native.Evidence(frames)
            views[uid] = solver.Shot.read(models[uid],cam,ev)
            del ev
        need(d.digest(frames)==uid,'changed_input')
        del frames
    print('linked / optical evidence',len(views),
          dict(Counter(v.reason for v in views.values())),room(),flush=True)
    which = {tuple(np.ravel(v['corners'])):k for k,v in models.items() if 'dims' in v}
    need(len(which)==sum('dims' in v for v in models.values()),'repeated_corners')
    def runner(base,state,camera):
        anchor = which[tuple(np.ravel(base['corners']))]
        return solver.compare(anchor,graph,views,base,camera)
    need(version==bindings() and lab.reference()==(models,cam) and
         graph==reference.edges(models) and ungraded(),'changed_inputs')
    bench.run(label,path=directory,source=bindings,arms=ARMS,runner=runner,kind=KIND)


if __name__=='__main__':
    if len(sys.argv)==2:
        run(sys.argv[1])
    elif len(sys.argv)==3 and sys.flags.no_user_site:
        import importlib.util
        spec = importlib.util.spec_from_file_location('normal_score',bench.HERE/'score.py')
        judge = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(judge)
        judge.run(*sys.argv[1:],path=directory,source=bindings,arms=ARMS,kind=KIND)
    else:
        raise SystemExit('pass a new run name or -s, name and prediction digest')
