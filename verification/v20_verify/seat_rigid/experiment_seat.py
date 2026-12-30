"""E97 development placements only. Freeze before scoring, no file inputs."""
from pathlib import Path
from collections import Counter
import sys
import re

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/'range_move'))
from small_job import start,room

if __name__=='__main__':
    start()

import real_height as p
from real_height import np,need,read,save,tr,d
import placement
from q6_middle import audit as q6

PRIOR='fff7e7c24dcb267410e3e6bb5656bafe92294a1a52ee9b6bad945299e626e6bb'
ESTIMATES=('refine','slope','absolute')
VARIANTS=tuple((key,mode) for key in ESTIMATES for mode in placement.PLACEMENTS)
ARMS=(*ESTIMATES,*(key+'_'+mode for key,mode in VARIANTS))


def binding():
    return {**p.version(),**d.version(*HERE.glob('*.py'),Path(q6.__file__))}


def controls():
    models,cam=p.reference()
    ctl=read(p.ROOT/'.sim_out/v20/face_information/02/predictions.json',PRIOR)
    need(ctl['scope']=='e97_dev' and ctl['pairs']==216 and
         ctl['authority'] is ctl['blind'] is ctl['device'] is ctl['operator_confirmed'] is False
         and {k:r['refine'] for k,r in ctl['rows'].items()}==models,'unknown_basis')
    keep={}
    for key,row in ctl['rows'].items():
        keep[key]={name:row[name] for name in ESTIMATES}
        for name,c in keep[key].items():
            need(tr.shape(c,cam)==c,'bad_prior')
            if c!=models[key]:
                need(row['cycles'] and row['choice'][name]=='used','unverified_edge')
    return keep,models,cam


def dest(label):
    need(re.fullmatch('[a-z][a-z0-9_]{0,20}',label),'bad_run')
    out=p.ROOT/'.sim_out/v20/seat_rigid'/label
    need(out.resolve()==out,'bad_alias')
    return out


def run_one(frames,cam,ctrl):
    base=ctrl['refine']
    n=h=state=initial=None
    if 'dims' in base:
        initial,state,anchor=tr.anchors(frames,dict(cam))
        need(state is not None and base==anchor and state.chart.cam==cam
             and state.trace['floor_observed'] is True and state.zones is None
             and 0.<=state.trace['motion']<=1.,'different_baseline')
        n,h=state.chart.n,state.chart.h
    row={**ctrl,'reason':{},'support':None if state is None else [n.tolist(),float(h)]}
    checked={}
    for est,mode in VARIANTS:
        key=est+'_'+mode
        candidate=ctrl[est]
        out,reason=candidate,'no_solid'
        if state is not None:
            origin='refine' if candidate==base else est
            if (origin,mode) not in checked:
                try:
                    model=placement.place(cam,n,h,candidate,mode)
                    verified=p.duel_mv.validate(frames,state.chart,base,model,state.evidence,
                                                state.proposal['method'])
                    need(model==verified,'veto_changed_model')
                    reason='used'
                    out=model
                except p.measure.NUMERIC as exc:
                    reason=str(exc)[:76] or 'disagreement'
                checked[origin,mode]=(out,reason)
            out,reason=checked[origin,mode]
        row[key]=out
        row['reason'][key]=reason
    if state is not None:
        # All candidate placements have already passed or failed. This
        # diagnostic cannot influence any proposal, threshold or vote.
        need(tr.shape(state.proposal,cam)==base,'anchor_mutation')
        q6.isolated()
        exact,diag=q6.from_initial(frames,cam,initial,state,base)
        need(exact==base and tr.shape(state.proposal,cam)==base,'diagnostic_mutation')
        row['middle']=diag
    else:
        row['middle']=dict(path='refused',tiles=0)
    return row


def check(row,ctrl,cam,verify=False):
    need({a:row[a] for a in ESTIMATES}==ctrl,'changed_prior')
    need((row['middle']['path']=='refused')==('dims' not in row['refine']),'wrong_diagnostic')
    need((row['support'] is not None)==('dims' in row['refine']),'lost_plane')
    for est,mode in VARIANTS:
        key=est+'_'+mode
        base,alt=row[est],row[key]
        if row['reason'][key]!='used':
            need(alt==base,'silent_change')
            continue
        n,h=row['support']
        need('dims' in base and base['dims']==alt['dims'] and
             alt['volume_cm3']==base['volume_cm3'] and tr.shape(alt,cam)==alt,
             'not_rigid')
        if verify:
            fresh=placement.place(cam,np.array(n),h,base,mode)
            need(all(np.allclose(fresh[k],alt[k],rtol=0.,atol=1.e-7) for k in fresh),
                 'wrong_transform')


def predict(label):
    need(np.__version__=='2.0.2' and not sys.flags.no_user_site and
         p.native.connect() and p.ungraded(),'wrong_estimator')
    out=dest(label)
    need(not (out/'predictions.json').exists(),'new_label_required')
    code=binding()
    data,models,cam=controls()
    out.mkdir(exist_ok=True,parents=True)
    title=dict(kind='e97_rigid_floor_01',prior=PRIOR,reference=p.PRIOR,arms=list(ARMS),
               source=code,inputs=216,publishable=False,development_only=True,
               board=False,operator_confirmed=False,blind=False,accuracy_verified=False)
    if not (out/'start.json').exists():
        save(out/'start.json',title)
    token=(out/'start.sha256').read_text().strip()
    need(read(out/'start.json',token)==title,'changed_setup')
    table,parts={},[]
    for i,(uid,frames) in enumerate(p.exposures(models,cam,budget_check=room)):
        file=out/('case%02d.json'%i)
        link=parts[-1] if parts else token
        if not file.exists():
            need(not any((out/('case%02d.json'%a)).exists() for a in range(i+1,27)),'missing_prefix')
            row=run_one(frames,cam,data[uid])
            check(row,data[uid],cam)
            need(d.digest(frames)==uid and p.ungraded(),'modified_roll')
            save(file,dict(link=link,key=uid,row=row))
            print('completed',i+1,'of 27',flush=True)
        digest=file.with_suffix('.sha256').read_text().strip()
        item=read(file,digest)
        need(item['link']==link and item['key']==uid,'changed_prefix')
        check(item['row'],data[uid],cam)
        parts.append(digest)
        table[uid]=item['row']
        del frames
    need(len(table)==27 and controls()==(data,models,cam) and
         binding()==code and p.ungraded(),'incomplete_or_changed')
    for a in ARMS[len(ESTIMATES):]:
        print(a,Counter(r['reason'][a] for r in table.values()))
    print('peak',room())
    diagnostic=q6.summarize({k:r['middle'] for k,r in table.items()})
    save(out/'predictions.json',dict(**title,parts=parts,rows=table,peak=room(),
                                     diagnostic=diagnostic))


if __name__=='__main__':
    predict(*sys.argv[1:])
