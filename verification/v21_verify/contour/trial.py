"""Explicit two-process replay. Only paired corrections in the base model's basin."""
from pathlib import Path
import importlib.util
from hashlib import sha256
import re
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]/'v20_verify/seat_rigid'))
import small_job

if __name__ == '__main__':
    small_job.start()

sys.path.insert(0, str(HERE.parent/'support_fit'))
import predict as bench
from geometry_v11.v21 import contour

ARMS = ('refine', 'single', 'double', 'guarded')
KIND = 'v21_contour'


def directory(name):
    bench.need(re.fullmatch('[a-z][a-z0-9_]{0,23}', name), 'bad_label')
    out = bench.d.ROOT/'.sim_out/v21/contour'/name
    bench.need(out.resolve() == out, 'aliased_output')
    return out


def bindings():
    allowed = {'support_fit', 'contour'}
    bench.need(all(not k.startswith('geometry_v11.v21.') or k.split('.')[2] in allowed
                   for k in sys.modules), 'cross_import')
    prefix = 'software/host_pc/geometry_v11/v21/'
    code = {k:v for k,v in bench.lab.version().items() if not k.startswith(prefix)}
    pkg = Path(contour.__file__).parent.parent
    files = [*pkg.glob('*.py'), *[p for m in allowed for p in (pkg/m).glob('*.py')],
             Path(bench.__file__), Path(bench.__file__).with_name('score.py'),
             Path(__file__), Path(small_job.__file__), bench.V20/'center_ray/score_center.py']
    code.update({p.relative_to(bench.d.ROOT).as_posix(): sha256(p.read_bytes()).hexdigest()
                 for p in files})
    return code


def propose(base, st, cam):
    ev = st.evidence
    pose = contour.Pose.from_vertices(base['corners'])
    start, final, audit = contour.estimate(pose, cam, st.chart.n, st.chart.h,
        st.trace['floor']['sigma_px'], ev.eyes, *ev.observed, radius=5.)
    guarded = None
    try:
        guarded = contour.inspect(final, cam, audit)
    except bench.measure.NUMERIC:
        pass
    return dict(single=start, double=final, guarded=guarded), audit

if __name__ == '__main__':
    options = dict(path=directory, source=bindings, arms=ARMS, kind=KIND)
    if len(sys.argv) == 2:
        bench.run(sys.argv[1], runner=propose, **options)
    elif len(sys.argv) == 3 and sys.flags.no_user_site:
        spec = importlib.util.spec_from_file_location('strip_summary', bench.HERE/'score.py')
        score = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(score)
        score.run(*sys.argv[1:], **options)
    else:
        raise SystemExit('predict with a run name; grade with python -s and a SHA-256')
