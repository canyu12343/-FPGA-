"""Check observability on the sealed 720p development stops. No grading data."""
from hashlib import sha256
import json
from pathlib import Path
import shutil
import sys

HERE = Path(__file__).resolve().parent
VERIFY = HERE.parent
PARENT = "roof_motion2"
SEAL = "d56cca3ba6c76a5fe1d48afcb1a6376fe638b4cf35258738e8ed32253c957622"


def sealed(base, check):
    doc, ref, _, meta = base.provenance(PARENT, SEAL)
    visits, samples = [], []
    for generation, cam, frames in base.profiles.selected(ref["scan"], ref["scan_sha"]):
        check()
        base.ensure(generation == len(visits)+1 and cam == meta['cam']
                    and len(frames) == 8, 'unexpected_burst')
        v, _, _ = base.baseline.acquire(frames, cam, primary=True)
        visits.append(v)
        samples.append(base.floor_anchor.sample(frames, v))
        del frames
        check()
    plan = base.early_solver.freeze(visits, confirmed=True, same_support=True)
    base.ensure(plan.payload.decode() == doc['arms']['rescue']['frozen'],
                'baseline_reconstruction_changed')
    return visits, samples, plan


def analyse(samples, solver, base, check):
    from geometry_v11.panels import Rejected
    visits, supports, plan = sealed(base, check)
    check()
    report = dict(scope='movie_a_three_stops_only', source=SEAL, plan=plan.digest,
                  grading=False, blind=False, publish=False, physical=False,
                  diagnostic_only=True, metric_authorized=False)
    try:
        cam, up, h, data = samples.measure(visits, supports, plan, check)
    except Rejected as exc:
        return dict(report, observation='refused', reason=str(exc))
    q = [[row[0] for row in stop_set] for stop_set in data]
    lines = [[[[(xy, sd) for j, _, xy, sd in row[1] if j == eye]
               for eye in (0, 1)] for row in stop_set] for stop_set in data]
    report.update(observation='ok', sites=[[r[2] for r in half] for half in data],
                  original_up=up.tolist(), original_height_mm=h)
    check()
    report.update(solution=solver.solve(cam, q, lines))
    return report


def main():
    if (sys.argv[1:] != ['--synthetic-stops'] or not sys.dont_write_bytecode
            or not sys.flags.utf8_mode or min(shutil.disk_usage(p).free for p in (HERE, 'C:/')) < 20<<30):
        raise SystemExit('require space and -B -X utf8 diagnose.py --synthetic-stops')
    sys.path[:0] = [str(HERE), str(VERIFY), str(VERIFY/'floor_anchor')]
    from rim_accelerate import budget
    budget.LIMIT = 432*budget.MIB
    budget.reserve()
    import trial_floor as base
    import samples
    import solve
    budget.check()
    import cv2
    cv2.ocl.setUseOpenCL(False)
    cv2.setNumThreads(1)
    sources = base.sources()
    sources.update(base.baseline.seq.ledger.versions(
        Path(__file__), Path(samples.__file__), Path(solve.__file__), Path(budget.__file__)))
    base.ensure(Path(solve.__file__) == HERE/'solve.py' and Path(samples.__file__) == HERE/'samples.py',
                'shadowed_module')
    report = analyse(samples, solve, base, budget.check)
    base.ensure(not {'movie_stage', 'movie_score', 'movie_grade', 'judge'} & sys.modules.keys(),
                'unexpected_grader')
    base.unchanged(sources)
    report['source_set'] = sha256(json.dumps(sources, sort_keys=True).encode()).hexdigest()
    report['peak_mib'] = budget.check()
    print(json.dumps(base.hd._plain(report), sort_keys=True, allow_nan=False))


if __name__ == '__main__':
    main()
