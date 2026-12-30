"""Post-seal aggregate score of the E97 three-view height control."""
import sys
from pathlib import Path
if not sys.flags.no_user_site or not sys.dont_write_bytecode or __name__!='__main__':
    raise SystemExit('use python -s -B -X utf8 real_grade.py NAME SHA256')
from real_runtime import start
start()
import real_height as p
from score_center import compare


def run(label,seal):
    p.need(p.np.__version__=='1.26.4' and p.ungraded(),'isolated_score_required')
    root=p.folder(label)
    path=root/'prediction.json'
    doc=p.read(path,seal)
    models,cam=p.reference()
    _,pick=p.associations(models)
    p.need(doc['scope']=='e97_development_only' and doc['control']==p.PRIOR
           and doc['schema']=='independent_print_height_1' and doc['checked']==216
           and doc['blind'] is doc['publishable'] is doc['board'] is False
           and doc['operator_confirmed'] is doc['accuracy_verified'] is False
           and doc['source']==p.version() and doc['arms']==list(p.ARMS)
           and {k:r['refine'] for k,r in doc['rows'].items()}==models,'changed_pred')
    for k,r in doc['rows'].items():
        for branch in p.ARMS[1:]:
            model=r[branch]
            p.need(p.tr.shape(model,cam)==model,'different_shape')
            if r['reason'][branch]=='used':
                p.need(k in pick and 'dims' in model,'missing_link')
                anchor=models[k]
                ratio=model['dims'][2]/anchor['dims'][2]
                p.need(abs(p.np.log(ratio))<=p.np.log(1.08) and
                       p.np.allclose(p.np.array(anchor['corners'])*ratio,model['corners'],
                                     rtol=1.e-10,atol=1.e-10),'nonuniform_scale')
                if branch.endswith('_joint'):
                    p.need(model==r[branch[:-6]],'unverified_candidate')
            else:
                p.need(model==models[k],'changed_refusal')
    p.need(p.ungraded(),'early_labels')
    import grade
    p.need(Path(grade.__file__).resolve()==p.d.DRIVER/'grade.py','wrong_grader')
    scores=grade.evaluate(doc['rows'],p.ARMS)
    from field_terminal_score import LIMITS
    table={key:compare(scores,key,LIMITS) for key in p.ARMS}
    for key,v in table.items():
        print(key,v['models'],'empty',v['false'],*(f"{m} {v[m]['passes']} "
            f"+{v[m]['gain']} -{v[m]['loss']} med {v[m]['matched_med_pct'][-1]}"
            for m in ('sides','four','range','five')))
    p.need(doc==p.read(path,seal) and p.version()==doc['source'],'changed_during_scoring')
    p.save(root/'aggregate.json',dict(seal=seal,table=table,peak=p.room(),
           development_only=True,publishable=False))


run(*sys.argv[1:])
