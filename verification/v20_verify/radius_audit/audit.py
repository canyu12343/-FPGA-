"""One-core Windows entry. No output files, no generic data path."""
from hashlib import sha256
import json
from pathlib import Path
import sys
import unittest


def main(argv):
    if argv not in (['--test'], ['--synthetic'], ['--geometry']):
        raise SystemExit('choose exactly one of --test, --synthetic, --geometry')
    if not sys.dont_write_bytecode or not sys.flags.utf8_mode:
        raise SystemExit('use python -B -X utf8')
    here = Path(__file__).resolve().parent
    sys.path[:0] = [str(here), str(here.parent)]
    from rim_accelerate import budget
    budget.LIMIT = 96*budget.MIB
    budget.reserve()  # Before numpy; pinned core, idle priority and job limit.
    budget.check()
    import numpy as np
    sources = [*sorted(here.glob('*.py')), Path(budget.__file__).resolve()]

    def binding():
        return {p.name: sha256(p.read_bytes()).hexdigest() for p in sources}

    before = binding()
    if argv == ['--test']:
        import test_tangent
        suite = unittest.defaultTestLoader.loadTestsFromModule(test_tangent)
        result = unittest.TextTestRunner(verbosity=2).run(suite)
        if not result.wasSuccessful():
            raise SystemExit(1)
        record = dict(checks=result.testsRun)
    elif argv == ['--synthetic']:
        import simulation
        record = dict(mode='synthetic_only', cases=simulation.compare(),
                      real_data=False, publishable=False)
    else:
        import sealed_geometry
        record = sealed_geometry.receipt_audit(budget.check)
    if before != binding():
        raise SystemExit('changed_source')
    record.update(numpy=np.__version__, peak_mib=budget.check(),
                  script_set_sha256=sha256(json.dumps(before, sort_keys=True).encode()).hexdigest())
    print(json.dumps(record, sort_keys=True, indent=2, allow_nan=False))


if __name__ == '__main__':
    main(sys.argv[1:])
