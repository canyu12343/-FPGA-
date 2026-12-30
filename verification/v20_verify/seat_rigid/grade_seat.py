"""Independent post-seal shape, linkage and aggregate checks."""
from pathlib import Path
import sys

if not sys.flags.no_user_site or not sys.dont_write_bytecode or __name__!='__main__':
    raise SystemExit("use -s -B -X utf8")
sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'range_move'))
from small_job import start
start()
import experiment_seat as e
from experiment_seat import read,need,np,p,room
from score_center import compare


def run(label,sha):
    out=e.dest(label)
    doc=read(out/'predictions.json',sha)
    need(doc['kind']=='e97_rigid_floor_01' and doc['prior']==e.PRIOR and doc['reference']==p.PRIOR and
         np.__version__=='1.26.4' and doc['inputs']==216 and doc['arms']==list(e.ARMS)
         and doc['source']==e.binding() and doc['development_only'] is True
         and all(doc[k] is False for k in ('board','publishable','blind','operator_confirmed','accuracy_verified')),
         'wrong_score')
    data,_,cam=e.controls()
    rows=doc['rows']
    need(set(rows)==set(data) and len(rows)==len(doc['parts'])==27,'changed_inputs')
    prev=(out/'start.sha256').read_text().strip()
    startdoc=read(out/'start.json',prev)
    need(all(doc[k]==v for k,v in startdoc.items()),'wrong_version')
    seen=set()
    for i,part in enumerate(doc['parts']):
        item=read(out/('case%02d.json'%i),part)
        k=item['key']
        need(k not in seen and item['link']==prev and rows[k]==item['row'],'changed_record')
        seen.add(k)
        e.check(rows[k],data[k],cam,True)
        prev=part
    need(p.ungraded(),'early_scoring')
    import grade
    need(Path(grade.__file__).resolve()==p.d.DRIVER/'grade.py','wrong_grader')
    scores=grade.evaluate(rows,e.ARMS)
    from field_terminal_score import LIMITS
    report={key:compare(scores,key,LIMITS) for key in e.ARMS}
    for est,mode in e.VARIANTS:
        key=est+'_'+mode
        need(all(report[key][k]==report[est][k] for k in
                 ('sides','four','models','false','tight')),'changes_dimensions')
    for key,v in report.items():
        print(key,'sides',v['sides']['passes'],'four',v['four']['passes'],
              *(f"{m} {v[m]['passes']} +{v[m]['gain']} -{v[m]['loss']} med {v[m]['matched_med_pct'][-1]}"
                for m in ('range','five')))
    need(doc==read(out/'predictions.json',sha) and e.binding()==doc['source'],'drift')
    e.save(out/'summary.json',dict(seal=sha,stats=report,peak=room(),publishable=False,development_only=True))


run(*sys.argv[1:])
