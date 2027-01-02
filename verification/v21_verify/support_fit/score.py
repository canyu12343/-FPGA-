"""The independent E97 label reader is imported only after all predictions verify."""
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]/'v20_verify/seat_rigid'))
import small_job
if __name__ == '__main__':
    small_job.start()

import predict as pr
from predict import np, d, tr, ungraded, need, lab, room
from score_center import compare


def verify(label, digest, *, path=pr.directory, source=pr.bindings,
           arms=pr.ARMS, kind=pr.KIND):
    need(sys.flags.no_user_site and np.__version__=='1.26.4' and ungraded(),
         'separate_grader_required')
    file = path(label)/'predictions.json'
    data = pr.read(file, digest)
    need(data['kind']==kind and data['arms']==list(arms) and data['source']==source()
         and data['prior']==lab.PRIOR and data['inputs']==216 and
         all(data[k] is v for k,v in pr.FLAGS.items()), 'wrong_input')
    models, cam = lab.reference()
    rows = data['rows']
    need(len(rows)==27 and {key:r['refine'] for key,r in rows.items()}==models,
         'cohort_mismatch')
    for row in rows.values():
        for name in arms:
            item = row[name]
            need(tr.shape(item,cam)==item, 'bad_geometry')
            if row['decision'].get(name)=='used':
                need('dims' in row['refine'] and 'dims' in item, 'no_support')
            else:
                need(item==row['refine'], 'fallback_changed')
    need(ungraded(), 'labels_already_imported')
    return file, data


def summary(rows, arms):
    import grade
    need(Path(grade.__file__).resolve()==d.DRIVER/'grade.py','wrong_grader')
    scores = grade.evaluate(rows,arms)
    from field_terminal_score import LIMITS
    out = {}
    for key in arms:
        stats = compare(scores,key,LIMITS)
        err = np.array([r[key]['rel_pct'][:4] for r in scores if 'rel_pct' in r[key]])
        stats['p50_lwhv'] = np.median(err,axis=0).round(4).tolist()
        stats['p90_sides'] = round(float(np.percentile(err[:,:3].max(1),90)),4)
        stats['p90_volume'] = round(float(np.percentile(err[:,3],90)),4)
        print(key, 'models/empty', stats['models'],stats['false'],'S/V/R/5',
              *(('%d(+%d/-%d)'%(stats[k]['passes'],stats[k]['gain'],stats[k]['loss']))
                for k in ('sides','four','range','five')), 'median',stats['p50_lwhv'],
              'worst-side P90',stats['p90_sides'])
        out[key] = stats
    return out


def run(label, digest, *, path=pr.directory,source=pr.bindings,arms=pr.ARMS,kind=pr.KIND):
    file, data = verify(label,digest,path=path,source=source,arms=arms,kind=kind)
    stats = summary(data['rows'],arms)
    need(pr.read(file,digest)==data and source()==data['source'],'changed_measurements')
    pr.save(file.with_name('summary.json'),dict(seal=digest,stats=stats,peak=room(),**pr.FLAGS))


if __name__=='__main__':
    run(*sys.argv[1:])
