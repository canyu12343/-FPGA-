"""Separate score worker. No label import until the external SHA and all arms pass."""
from pathlib import Path
import re
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent/'seat_rigid'))
import small_job
if __name__ == '__main__':
    small_job.start()

sys.path.insert(0, str(HERE))
from receipts import (ARMS, SCOPE, d, history, np, require, root, sources, ungraded,
                      verify, write)


def summarize(records, prior):
    from field_lab_score import LIMITS
    boxes = [r for r in records if r['role'] != 'empty']
    empty = [r for r in records if r['role'] == 'empty']
    measured = [r for r in boxes if r['role'] == 'measured']
    missing = [r for r in boxes if prior[r['source']]['attempted']]
    require((len(boxes), len(measured), len(missing), len(empty)) == (21, 10, 2, 6),
            'wrong_denominators')

    def flags(arm):
        sides = [bool(r[arm]['pass_sides']) for r in boxes]
        four = [bool(ok and r[arm]['rel_pct'][3] < LIMITS[r['tier']])
                for ok, r in zip(sides, boxes, strict=True)]
        return dict(sides=sides, four=four, five=[bool(r[arm]['pass_all']) for r in measured],
                    tight=[bool(r[arm]['tight']) for r in boxes])

    all_hits = {arm: flags(arm) for arm in ARMS}
    result = {}
    for arm in ARMS:
        hits = all_hits[arm]
        entry = dict(counts={k: sum(v) for k, v in hits.items()},
                     models=sum('rel_pct' in r[arm] for r in boxes),
                     empty_false=sum(bool(r[arm]['false']) for r in empty),
                     recovered=sum('rel_pct' in r[arm] for r in missing),
                     recovered_sides=sum(bool(r[arm]['pass_sides']) for r in missing))
        for base in ('refine', 'front_bundle'):
            entry['gain_loss_vs_'+base] = {
                k: [sum(a and not b for a, b in zip(v, all_hits[base][k], strict=True)),
                    sum(b and not a for a, b in zip(v, all_hits[base][k], strict=True))]
                for k, v in hits.items()}
        result[arm] = entry
    for name, expected in (('refine', 19), ('front_bundle', 21)):
        a = result[name]
        require((a['models'], a['counts']['sides'], a['counts']['four'],
                 a['counts']['five'], a['empty_false']) == (expected, 9, 4, 2, 0),
                'changed_control_score')
    require(all(item['empty_false'] == 0 for item in result.values()), 'false_positive')
    paired = [r for r in missing if 'rel_pct' in r['profile']]
    delta = [np.asarray(r['profile']['rel_pct'][:4])-np.asarray(r['front_bundle']['rel_pct'][:4])
             for r in paired]
    return result, dict(pairs=len(delta),
                        profile_minus_front_abs_error_pp_lwhv=[np.round(a, 6).tolist() for a in delta],
                        worse_lwhv=np.sum(np.array(delta) > 0., axis=0).tolist() if delta else [])


def main(label, seal):
    require(sys.flags.no_user_site and np.__version__ == '1.26.4'
            and re.fullmatch('[0-9a-f]{64}', seal), 'wrong_score_environment_or_seal')
    ungraded()
    dest = root(label)
    source = dest/'predictions.json'
    target = dest/'summary.json'
    require(not target.exists() and not target.with_suffix('.sha256').exists(), 'already_scored')
    packet = history.sealed(source, seal)
    cam, _, prior = history.controls()
    rows = verify(packet, dest, cam, prior)
    require(history.digest(source) == seal, 'changed_before_grade')
    ungraded()
    import grade
    require(Path(grade.__file__).resolve() == d.DRIVER/'grade.py', 'wrong_grader')
    stats, paired = summarize(grade.evaluate(rows, ARMS), prior)
    require(packet['source'] == sources() and history.sealed(source, seal) == packet,
            'changed_during_grade')
    write(target, dict(scope=SCOPE, prediction_sha256=seal, summary=stats,
                       paired=paired, targets=21, measured=10, empty=6,
                       scoring_peak_mib=small_job.room()))
    for key, item in stats.items():
        print(key, 'models', item['models'], item['counts'], 'empty', item['empty_false'],
              'recovered', item['recovered'], 'sides', item['recovered_sides'])
    print('paired errors, percentage points', paired)


if __name__ == '__main__':
    main(*sys.argv[1:])
