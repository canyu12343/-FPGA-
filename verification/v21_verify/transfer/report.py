"""Only the separate grader can read the E97 development references."""
import importlib.util
import sys
from pathlib import Path

if __name__ == '__main__':
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'v20_verify/seat_rigid'))
    import small_job
    small_job.start()

    import forecast as f
    # Real replay prepends historical directories (including v10/score.py).
    # Never import a generic "score" by name into this verifier.
    spec = importlib.util.spec_from_file_location(
        'strip_summary', f.HERE.parent/'support_fit/score.py')
    score = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(score)
    f.need(Path(score.__file__).resolve() == f.HERE.parent/'support_fit/score.py',
           'unexpected_audit')
    score.run(*sys.argv[1:], path=f.directory, source=f.bindings, arms=f.ARMS, kind=f.KIND)
