"""Verify station decisions before joining the archived E97 development gauges."""

from collections import Counter
from hashlib import sha256
import json
from math import prod
from pathlib import Path
from statistics import median
import subprocess
import sys

from decision import BINS, CASE, EXPECTED, assess, inspect, require


HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
STUDIO = ROOT / 'software/host_pc/geometry_v11/studio'
ARCHIVE = ROOT / '.sim_out/v19/duel_a_pred_20261227_125726_761841.json'
SEAL = '3e96a18a32d0d0be49e369f4fe63d024552122fc3b5bde1e2893f2c5ec843545'


SIZES = range(70, 101)


def gates(size):
    return {k: tuple(x * size / 100 for x in v) for k, v in BINS.items()}


def bind(stress=False):
    code = {n: sha256((STUDIO / n).read_bytes()).hexdigest()
            for n in ('packing.js', 'parcel-desk.js', 'parcel-rules.js')}
    data = ARCHIVE.read_bytes()
    require(sha256(data).hexdigest() == SEAL, 'changed_prediction')
    source = json.loads(data)
    require(source['development_only'] is True and source['blind'] is False and
            source['type'] == 'duel_e97_v1' and len(source['rows']) == 27, 'wrong_partition')
    options = ['--stress'] if stress else []
    result = subprocess.run(['node', '--max-old-space-size=64', str(HERE / 'plan.cjs'), *options],
                            check=True, stdout=subprocess.PIPE, timeout=18)
    require(len(result.stdout) < (1024 if stress else 128) * 1024, 'oversized_result')
    decision = json.loads(result.stdout)
    require(decision['pred'] == SEAL and decision['settings'] == EXPECTED and
            decision['code'] == code and decision['physical'] is False and
            decision['registered'] == 0 and decision['accuracy_verified'] is False and
            decision['development_only'] is True, 'changed_method')
    estimates = decision['predictions']
    require(set(estimates) == set(source['rows']), 'missing_response')
    checked = {}
    for uid, item in estimates.items():
        ref = source['rows'][uid]['refine']
        if 'dims' not in ref:
            require(item is None and ref.get('reason'), 'lost_refusal')
            continue
        keys = ({f'{size}/{k}': (k, gates(size)) for size in SIZES for k in CASE}
                if stress else {k: (k, BINS) for k in CASE})
        require(item and ref['dims'] == item['dims'] and set(item['plans']) == set(keys),
                'changed_geometry')
        checked[uid] = {k: (plan['kind'], inspect(item['dims'], plan, *keys[k]))
                        for k, plan in item['plans'].items()}
    print('sealed choices', sha256(result.stdout).hexdigest(), flush=True)
    return source['rows'], checked


def compare(source, checked, stress=False):
    require('grade' not in sys.modules, 'premature_labels')
    sys.path.insert(0, str(ROOT / 'verification/v19_verify'))
    import grade
    require(Path(grade.__file__).resolve() == ROOT / 'verification/v19_verify/grade.py',
            'unexpected_grade')
    records = grade.evaluate(source, ['refine'])
    require(len(records) == 27 and len({r['source'] for r in records}) == 27,
            'wrong_population')
    full = [r for r in records if r['role'] != 'empty']
    pairs = [r for r in full if r['source'] in checked]
    no_box = [r for r in records if r['role'] == 'empty']
    require(len(pairs) == len(checked) == 19 and len(full) == 21 and len(no_box) == 6
            and not any(r['refine']['false'] for r in no_box), 'changed_coverage')
    err = [r['refine']['rel_pct'] for r in pairs]
    covered = sum(all(.97 * d <= t <= 1.03 * d for d, t in zip(r['refine']['estimate'][:3],
                      r['refine']['truth'][:3])) for r in pairs)
    print('full', len(full), 'models', len(pairs), 'empty_no_action', len(no_box),
          'all_three_in_envelope', covered,
          'median_volume_pct', round(median(e[3] for e in err), 3))
    for key in CASE:
        tally, free = Counter(), []
        for r, size in ((r, s) for r in full for s in (SIZES if stress else [100])):
            if r['source'] not in checked:
                tally['withheld'] += 1
                continue
            ruler = r['refine']['truth']
            require(abs(prod(ruler[:3])/1000-ruler[3]) < 1e-4, 'invalid_volume')
            kind, orders = checked[r['source']][f'{size}/{key}' if stress else key]
            choice = assess(ruler[:3], key, kind, orders, gates(size))
            tally[kind] += 1
            for k in ['sent', 'optimal', 'larger', 'unsafe']:
                tally[k] += int(choice[k])
            if kind in BINS:
                free.append(choice['gap_mm'])
        require(tally['sent'] == tally['optimal'] + tally['larger'] + tally['unsafe']
                and sum(tally[n] for n in (*BINS, 'withheld', 'unfit', 'oversize', 'review'))
                == len(full) * (len(SIZES) if stress else 1), 'lost_outcome')
        print(key, json.dumps(dict(tally), sort_keys=True), 'worst_actual_margin_mm',
              round(min(free), 3) if free else None)


if __name__ == '__main__':
    stress = sys.argv[1:] == ['--stress']
    require(sys.dont_write_bytecode and sys.flags.no_user_site and (len(sys.argv) == 1 or stress),
            'use_python_minus_s_B')
    compare(*bind(stress), stress=stress)
