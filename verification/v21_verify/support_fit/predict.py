"""Sealed, anonymous, bounded E97 comparison. No scorer, camera, or file discovery."""
from pathlib import Path
import re
import sys
from time import perf_counter
from collections import Counter

HERE = Path(__file__).resolve().parent
V20 = HERE.parents[1]/'v20_verify'
sys.path[:0] = [str(V20/'seat_rigid'), str(V20/'range_move')]
import small_job
if __name__ == '__main__':
    small_job.start()

import real_height as lab
from real_height import d, tr, np, read, save, need, measure, ungraded
from geometry_v11.v21 import support_fit as alg
from geometry_v11.panels import Rejected

BRANCHES = ('direct', 'seat', 'auction', 'guarded')
ARMS = ('refine', *BRANCHES)
KIND = 'v21_strip_e97_dev'
room = small_job.room
FLAGS = dict(development_only=True, board=False, blind=False, publishable=False,
             accuracy_verified=False, operator_confirmed=False)


def directory(label):
    need(re.fullmatch('[a-z][a-z0-9_]{0,23}',label), 'bad_label')
    path = d.ROOT/'.sim_out/v21/support_fit'/label
    need(path.resolve() == path, 'aliased_output')
    return path


def bindings():
    # Bind all historical production files plus only this V21 experiment.
    # Other V21 research is never imported and can run independently.
    need(all(not k.startswith('geometry_v11.v21.') or
             k.startswith('geometry_v11.v21.support_fit') for k in sys.modules), 'cross_import')
    files = lab.version()
    prefix = 'software/host_pc/geometry_v11/v21/'
    files = {k:v for k,v in files.items() if not k.startswith(prefix)}
    extra = [*Path(alg.__file__).parent.glob('*.py'), Path(alg.__file__).parent.parent/'__init__.py',
             Path(__file__), HERE/'score.py', Path(small_job.__file__),
             V20/'center_ray/score_center.py']
    from hashlib import sha256
    files.update({p.relative_to(d.ROOT).as_posix():sha256(p.read_bytes()).hexdigest() for p in extra})
    return files


def proposed(base, st, cam):
    ev = st.evidence
    s = alg.Problem.create(base, cam, st.chart.n, st.chart.h, ev.eyes, *ev.observed)
    return s.compare()


def one(frames, st, base, cam, stack, runner):
    row = dict(refine=base,decision={},report={})
    if 'dims' not in base:
        return dict(row, **{name:base for name in stack},
                    reason='no_seed',elapsed_ms=0.,gate_ms=0.)
    need(st is not None and st.zones is None and st.trace['floor_observed'] is True and
         st.chart.cam == cam and 0.<=st.trace['motion']<=1., 'unexpected_evidence')
    begin = perf_counter()
    try:
        poses, diag = runner(base, st, cam)
        need(tuple(poses)==stack, 'incomplete_branch')
        row['report'] = tr.clean(diag)
    except Rejected as exc:
        poses = {}
        row['reason'] = str(exc)
    gate = perf_counter()
    reused = {}
    for arm in stack:
        z = poses.get(arm)
        candidate, why = base, row.get('reason','unchanged')
        if z is not None and not np.allclose(z.xyz,base['corners'],atol=1.e-7,rtol=0.):
            key = z.xyz.tobytes()
            if key not in reused:
                try:
                    m = z.model(cam)
                    check = lab.duel_mv.validate(frames, st.chart, base, m,
                                                 st.evidence, st.proposal['method'])
                    need(check == m, 'changed_after_gate')
                    candidate, why = m, 'used'
                except measure.NUMERIC as exc:
                    why = str(exc)[:75] or 'refused'
                reused[key]=(candidate, why)
            candidate, why = reused[key]
        row[arm] = candidate
        row['decision'][arm] = why
    row['elapsed_ms'] = 1000.*(gate-begin)
    row['gate_ms'] = 1000.*(perf_counter()-gate)
    need(tr.shape(st.proposal, cam)==base, 'anchor_changed')
    return row


def reasons(rows, arms):
    for arm in arms[1:]:
        print(arm, dict(Counter(row['decision'].get(arm,'no_seed') for row in rows.values())))


def run(label, *, path=directory, source=bindings, arms=ARMS, runner=proposed, kind=KIND):
    need(np.__version__=='2.0.2' and not sys.flags.no_user_site and
         lab.native.connect() and ungraded(), 'estimator_environment')
    root = path(label)
    need(not root.exists(), 'fresh_run_required')
    models, cam = lab.reference()
    version = source()
    rows = {}
    elapsed = []
    for i, (uid, frames) in enumerate(lab.exposures(models,cam,budget_check=room)):
        room()
        t = perf_counter()
        initial, state, old = tr.anchors(frames,dict(cam))
        need(old==models[uid], 'baseline_mismatch')
        initial_ms = 1000.*(perf_counter()-t)
        row = one(frames,state,old,cam,arms[1:],runner)
        need(d.digest(frames)==uid and ungraded(),'modified_input')
        row['seed_ms'] = initial_ms
        rows[uid] = row
        if state is not None:
            elapsed.append([initial_ms, row['elapsed_ms'], row['gate_ms']])
        if (i+1)%5==0:
            print('completed',i+1,'/27',flush=True)
        del initial, state, frames
    need(len(rows)==27 and lab.reference()==(models,cam) and ungraded() and
         source()==version, 'input_or_method_changed')
    reasons(rows,arms)
    times = np.percentile(elapsed,[50,90],axis=0).round(3).tolist()
    print('ms on models, P50/P90 (base, all variants, shared vetoes)',times)
    peak = room()
    print(peak)
    root.mkdir(parents=True,exist_ok=False)
    save(root/'predictions.json',dict(kind=kind,inputs=216,prior=lab.PRIOR,source=version,
         arms=list(arms),rows=rows,peak=peak,times=times, **FLAGS))


if __name__=='__main__':
    run(*sys.argv[1:])
