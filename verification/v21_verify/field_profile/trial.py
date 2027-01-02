"""Anonymous E97 test harness for algorithms that do not take any initial box.

Only the scorer knows which eight-pair windows contain no box. Predictions
must be sealed first, including failures to find a starting point. No
post-selection using old estimates or any ground truth is permitted.
"""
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
from predict import d, tr, lab, room, ungraded, np, need
from geometry_v11.v21 import assess

PACKAGES = ('support_fit', 'gravity_profile', 'contour', 'assess')
ARMS = ('refine','nomination','observed')


def folder(name):
    need(re.fullmatch('[a-z][a-z0-9_]{0,23}', name), 'bad_label')
    path = d.ROOT/'.sim_out/v21/field_profile'/name
    need(path.resolve()==path, 'alias')
    return path


def version(extra_files=(), extra_packages=()):
    allowed = {*PACKAGES, *extra_packages}
    need(all(not k.startswith('geometry_v11.v21.') or k.split('.')[2] in allowed
             for k in sys.modules), 'cross_import')
    prefix = 'software/host_pc/geometry_v11/v21/'
    pkg = d.ROOT/prefix
    paths = [*pkg.glob('*.py'), *[p for m in allowed for p in (pkg/m).glob('*.py')],
             Path(bench.__file__), Path(small_job.__file__), Path(__file__),
             bench.V20/'center_ray/score_center.py', *extra_files]
    code = {k:v for k,v in lab.version().items() if not k.startswith(prefix)}
    code.update({p.relative_to(d.ROOT).as_posix(): sha256(p.read_bytes()).hexdigest()
                 for p in paths})
    return code


def hypothesis(first, final, trace, cam):
    need(trace.get('metric_authorized') is False and trace.get('accuracy_verified') is False
         and trace.get('advisory_only') is True, 'no_authority')
    reject = dict(reason=trace['reason'])
    seed = tr.shape(first if first is not None else reject, cam)
    checked = tr.shape(final if final is not None else reject, cam)
    need(('dims' in checked) == (trace['reason']=='observed'), 'inconsistent_verdict')
    need('dims' not in checked or checked==seed, 'replaced_measurement')
    return dict(nomination=seed, observed=checked, audit=tr.clean(trace))


def acquire(label, *, runner=assess.evaluate, source=version):
    need(np.__version__=='2.0.2' and not sys.flags.no_user_site and lab.native.connect()
         and ungraded(), 'wrong_estimator')
    root = folder(label)
    need(not root.exists(), 'fresh_run_required')
    models, cam = lab.reference()
    code = source()
    rows = {}
    for uid, frames in lab.exposures(models,cam,budget_check=room):
        room()
        # No filenames, distances, labels, existing estimates or external floor.
        block = hypothesis(*runner(frames, dict(cam, width=640, height=480)), cam)
        need(d.digest(frames)==uid and ungraded() and uid not in rows, 'input_changed')
        rows[uid] = dict(block, refine=models[uid])
        if len(rows)%9==0:
            print('completed',len(rows),'/27',flush=True)
        del frames
    need(len(rows)==27 and lab.reference()==(models,cam) and ungraded()
         and source()==code, 'unsealed_cohort')
    print('reasons',dict(Counter(row['audit']['reason'] for row in rows.values())))
    print('ms P50/P90 all',np.percentile([r['audit']['total_ms'] for r in rows.values()],
                                       [50,90]).round(3).tolist())
    peak = room()
    print(peak)
    root.mkdir(parents=True,exist_ok=False)
    bench.save(root/'predictions.json',dict(kind='v21_unseeded',inputs=216,prior=lab.PRIOR,
               source=code,arms=list(ARMS),rows=rows,peak=peak,**bench.FLAGS))


def check(label, digest, source):
    need(sys.flags.no_user_site and np.__version__=='1.26.4' and ungraded(),
         'separate_grader_required')
    file = folder(label)/'predictions.json'
    doc = bench.read(file,digest)
    need(doc['kind']=='v21_unseeded' and doc['inputs']==216 and doc['arms']==list(ARMS)
         and all(doc[k] is v for k,v in bench.FLAGS.items()) and doc['source']==source()
         and doc['prior']==lab.PRIOR, 'wrong_input')
    models, cam = lab.reference()
    rows = doc['rows']
    need(len(rows)==27 and {k:v['refine'] for k,v in rows.items()}==models, 'wrong_cohort')
    for row in rows.values():
        out = hypothesis(row['nomination'],row['observed'],row['audit'],cam)
        need(dict(out,refine=row['refine'])==row, 'bad_record')
    need(ungraded(),'grader_loaded_early')
    return file, doc


def report(label, digest, *, source=version):
    file, doc = check(label,digest,source)
    from score_center import compare
    import grade
    need(Path(grade.__file__).resolve()==d.DRIVER/'grade.py', 'wrong_grader')
    scores = grade.evaluate(doc['rows'],ARMS)
    from field_terminal_score import LIMITS
    stats = {}
    for key in ARMS:
        info = compare(scores,key,LIMITS)
        errs = [r[key]['rel_pct'][:4] for r in scores if 'rel_pct' in r[key]]
        info['p50_lwhv'] = np.median(errs,axis=0).round(4).tolist() if errs else None
        print(key,'models/empty',info['models'],info['false'],'S/V/R/5',
              *[info[k]['passes'] for k in ('sides','four','range','five')],info['p50_lwhv'])
        stats[key]=info
    need(bench.read(file,digest)==doc and source()==doc['source'], 'changed_measurement')
    bench.save(file.with_name('summary.json'),dict(seal=digest,stats=stats,peak=room(),
                                                 **bench.FLAGS))


if __name__=='__main__':
    if len(sys.argv)==2:
        acquire(sys.argv[1])
    elif len(sys.argv)==3 and sys.flags.no_user_site:
        report(*sys.argv[1:])
    else:
        raise SystemExit('predict with a run name, grade with python -s and a SHA-256')
