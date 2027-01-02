"""One anonymous development roll. No user path, labels or post-hoc selection."""
from collections import Counter
from hashlib import sha256
from pathlib import Path
import re
import sys
from time import perf_counter

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]/'v20_verify/seat_rigid'))
import small_job

if __name__ == '__main__':
    small_job.start()

sys.path.insert(0, str(HERE.parent/'support_fit'))
import predict as bench
from predict import lab, room, tr, np, d, measure, need, ungraded
from geometry_v11.v21 import three_stop
from geometry_v11.v20.triad import triangles

ARMS = ('refine', *three_stop.ARMS)
KIND = 'v21_three_stop'


def directory(name):
    need(re.fullmatch('[a-z][a-z0-9_]{0,23}', name), 'bad_label')
    out = d.ROOT/'.sim_out/v21/three_stop'/name
    need(out.resolve() == out, 'aliased_output')
    return out


def bindings():
    allowed = {'support_fit', 'transfer', 'three_stop'}
    need(all(not k.startswith('geometry_v11.v21.') or k.split('.')[2] in allowed
             for k in sys.modules), 'cross_import')
    prefix = 'software/host_pc/geometry_v11/v21/'
    code = {k: v for k, v in lab.version().items() if not k.startswith(prefix)}
    pkg = Path(three_stop.__file__).parent.parent
    files = [*pkg.glob('*.py'), *[p for m in allowed for p in (pkg/m).glob('*.py')],
             Path(bench.__file__), Path(bench.__file__).with_name('score.py'),
             Path(__file__), HERE/'report.py', Path(small_job.__file__),
             bench.V20/'center_ray/score_center.py']
    code.update({p.relative_to(d.ROOT).as_posix(): sha256(p.read_bytes()).hexdigest()
                 for p in files})
    return code


def edges(models):
    doc = bench.read(d.ROOT/'.sim_out/v20/registration/first01/predictions.json', lab.PRIOR)
    graph = {u: set() for u in models}
    for a, b in doc['fit']['candidate_edges']:
        need(a != b and a in models and b in models and 'dims' in models[a] and
             'dims' in models[b] and b not in graph[a], 'bad_edge')
        graph[a].add(b)
        graph[b].add(a)
    return graph


def collect(models, cam, graph):
    views = {}
    rejected = Counter()
    for uid, frames in lab.exposures(models, cam, budget_check=room):
        if triangles(uid, graph):
            try:
                ev = lab.native.Evidence(frames)
                views[uid] = three_stop.Snapshot.measure(models[uid], cam, *ev.observed)
                del ev
            except measure.NUMERIC as exc:
                rejected[str(exc)[:42]] += 1
        del frames
    print('direct cycles at', len(views), 'usable locations, rejections', dict(rejected), flush=True)
    return views


def run(name):
    root = directory(name)
    need(not root.exists() and np.__version__ == '2.0.2' and not sys.flags.no_user_site
         and lab.native.connect() and ungraded() and 'score_center' not in sys.modules,
         'fresh_predictor_required')
    models, cam = lab.reference()
    version = bindings()
    graph = edges(models)
    t = perf_counter()
    views = collect(models, cam, graph)
    prep = (perf_counter() - t) * 1000.
    rows, times = {}, []
    for uid, frames in lab.exposures(models, cam, budget_check=room):
        old = models[uid]
        if triangles(uid, graph):
            initial, st, anchor = tr.anchors(frames, dict(cam))
            need(anchor == old and st is not None, 'baseline_mismatch')

            def runner(base, state, camera):
                return three_stop.compare(uid, graph, views, base, camera)

            row = bench.one(frames, st, old, cam, ARMS[1:], runner)
            times.append([row['elapsed_ms'], row['gate_ms']])
            del initial, st
        else:
            row = {k: old for k in ARMS}
            reason = 'no_cycle' if 'dims' in old else 'no_seed'
            row.update(decision=dict.fromkeys(ARMS[1:], reason), report={})
        rows[uid] = row
        del frames
    need(len(rows) == 27 and lab.reference() == (models, cam) and graph == edges(models)
         and ungraded() and bindings() == version and times, 'changed_run')
    bench.reasons(rows, ARMS)
    print('linked-count frequencies',
          dict(Counter(v['report']['linked'] for v in rows.values() if 'linked' in v['report'])))
    print('distinct pair choices',
          dict(Counter(v['report']['distinct_choices'] for v in rows.values() if 'distinct_choices' in v['report'])))
    speed = np.percentile(times, [50, 90], axis=0).round(3).tolist()
    print('P50/P90 ms on directly linked views (all proposals, veto)', speed, room())
    root.mkdir(parents=True, exist_ok=False)
    bench.save(root/'predictions.json', dict(kind=KIND, inputs=216, prior=lab.PRIOR,
               source=version, arms=list(ARMS), rows=rows, peak=room(),
               times=speed, prep_including_io_ms=prep, **bench.FLAGS))


if __name__ == '__main__':
    run(*sys.argv[1:])
