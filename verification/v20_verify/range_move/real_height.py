"""Closed E97 print associations, with independent locations and orientations.

This numerical control studies common range offsets. No calibration change,
fresh depth generation, label, filename selection or publishable measurement.
"""
from pathlib import Path
from collections import Counter,defaultdict
from itertools import combinations
import re
import sys
from real_runtime import HERE,budget,start,room


if __name__=='__main__':
    start()

from experiment import (d, tr, native, observations, need, read, save, sources,
                        reference, ROOT, PRIOR, np, measure, ungraded,duel_mv)
from geometry_v11 import panels
from geometry_v11.joint import lines
from udp_contest_v9 import reliable

BRANCHES=('common','contrast')
ARMS=('refine',*BRANCHES,'common_joint','contrast_joint')
cv2=d.cv2
require=panels.need


def folder(label):
    need(re.fullmatch(r'[a-z][a-z0-9_]{0,22}',label),'unsafe_label')
    p=ROOT/'.sim_out/v20/range_move'/label
    need(p.resolve()==p,'alias')
    return p


def version():
    return {**sources(),**d.version(*HERE.glob('real_*.py'),Path(budget.__file__),
            ROOT/'software/host_pc/udp_contest_v9.py')}


def associations(models):
    doc=read(ROOT/'.sim_out/v20/registration/first01/predictions.json',PRIOR)
    adjacent={u:set() for u in models}
    for u,v in doc['fit']['candidate_edges']:
        need(u!=v and u in adjacent and v in adjacent and u not in adjacent[v]
             and 'dims' in models[u] and 'dims' in models[v],'invalid_pair')
        adjacent[u].add(v)
        adjacent[v].add(u)
    options=defaultdict(list)
    count=0
    for triple in combinations(sorted(models),3):
        if not all(a in adjacent[b] for a,b in combinations(triple,2)):
            continue
        count+=1
        # Require a distance span, not a nominal distance, protocol ID or pose name.
        z=np.array([np.mean(np.asarray(models[k]['corners'])[:,2]) for k in triple])
        spread=np.std(1./z)/np.mean(1./z)
        if spread>=.15:
            for k in triple:
                options[k].append((float(spread),triple))
    # Choose exactly one per target, without access to new depths or validation.
    return count,{k:max(v)[1] for k,v in options.items()}


def samples(frames,cam,model):
    """Left ray intersection on visible planar interiors, at most one per tile."""
    pts=np.array(model["corners"])
    p=np.rint(panels.project(pts,cam)).astype('i')
    common=np.ones((480,640),bool)
    for f in frames:
        q=f['disp_q']
        common &= reliable(q,f['conf']) & (q>64)
    tiles=np.zeros(common.shape,bool)
    xlist,ylist=[],[]
    for high,axis in np.argwhere(lines.facing(pts,cam)):
        bit=int(lines.BITS[axis])
        a,b=lines.BITS[lines.BITS!=bit]
        four=high*bit+np.array([0,a,a+b,b])
        image=np.zeros(common.shape,'u1')
        cv2.fillConvexPoly(image,p[four],1)
        y,x=np.nonzero(common&~tiles&cv2.erode(image,np.ones((15,15),'u1')).astype(bool))
        if not len(y):
            continue
        point=pts[four]
        normal=np.cross(point[1]-point[0],point[3]-point[0])
        hz=model['dims'][2]*(panels.rays(np.c_[x,y],cam)@normal)/(point[0]@normal)
        require(np.isfinite(hz).all() and min(hz)>0.,'nonphysical_plane')
        tiles[y,x]=True
        xlist.append(np.c_[x,y])
        ylist.append(hz)
    require(len(xlist)>0,'empty_interior')
    u,v=np.concatenate(xlist).T
    k=(v//4)*160+u//4
    r=(u%4-1.5)**2+(v%4-1.5)**2
    order=np.lexsort((r,k))
    chosen=order[np.r_[True,np.diff(k[order])!=0]]
    require(len(chosen)>=24,'few_tiles')
    if len(chosen)>512:
        chosen=chosen[np.linspace(0,len(chosen)-1,512,dtype=int)]
    codes=np.array([f['disp_q'][v[chosen],u[chosen]] for f in frames],float)
    return np.concatenate(ylist)[chosen],codes/64.-cam['d_cx']


def fit(obs,cam,free,half=slice(None)):
    """Equal exposure mass. The unit height, bearing and pose remain per-view."""
    x=np.concatenate([np.broadcast_to(r,q[half].shape).ravel() for r,q in obs])
    y=np.concatenate([q[half].ravel() for _,q in obs])
    mass=np.concatenate([np.full(q[half].size,1./q[half].size) for _,q in obs])
    a,b=np.median(y/x),0.
    for _ in range(12):
        w=mass/(1.+((y-a*x-b)/.30)**2)
        mx=np.average(x,weights=w)
        if free:
            md=np.average(y,weights=w)
            den=np.sum(w*(x-mx)**2)
            require(den>0 and np.sqrt(den/w.sum())/mx>=.10,'poor_contrast')
            a=np.sum(w*(x-mx)*(y-md))/den
            b=md-a*mx
        else:
            a=np.sum(w*x*y)/np.sum(w*x*x)
    require(a>0 and np.isfinite([a,b]).all() and abs(b)<=1.,'unsafe_offset')
    return cam['fx']*cam['baseline_mm']/a


def shared(observations,cam,mode):
    require(all(s is not None for s in observations),'short_support')
    h,first,last=(fit(observations,cam,mode=='contrast',mask)
                  for mask in (slice(None),slice(4),slice(4,8)))
    require(abs(np.log(first/last))<=np.log(1.02),'half_disagreement')
    return h


def rescale(base,h,cam):
    dims=np.asarray(base['dims'])
    s=h/dims[2]
    require(abs(np.log(s))<=np.log(1.08),'large_scale')
    return measure.geometry(dims*s,np.asarray(base['corners'])*s,cam)


def exposures(models,camera,*,budget_check=room):
    seen=set()
    for key,frames,cam in observations.samples():
        budget_check()
        need(ungraded() and key in models and key not in seen and len(frames)==8 and
              cam==camera and d.digest(frames)==key,'different_window')
        seen.add(key)
        yield key,frames
        need(d.digest(frames)==key and ungraded(),'changed_input')
        del frames
    need(seen==set(models),'incomplete_roll')


def predict(label):
    dest=folder(label)
    need(not dest.exists() and not sys.flags.no_user_site and np.__version__=='2.0.2' and
         'score_center' not in sys.modules and native.connect() and ungraded(),'wrong_worker')
    code=version()
    models,cam=reference()
    counts,pick=associations(models)
    triples=sorted(set(pick.values()))
    active={u for group in triples for u in group}
    clues={}
    for key,frames in exposures(models,cam):
        if key in active:
            try:
                clues[key]=samples(frames,cam,models[key])
            except measure.NUMERIC:
                clues[key]=None
        del frames
    print('direct triangles',counts,'preferred triples',len(triples),'eligible',
          len(pick),'interior support',sum(c is not None for c in clues.values()),flush=True)
    values={}
    for triple in triples:
        votes=[clues[k] for k in triple]
        for mode in BRANCHES:
            try:
                values[triple,mode]=shared(votes,cam,mode)
            except measure.NUMERIC as exc:
                values[triple,mode]=str(exc)[:80] or 'refused'
    del clues
    checks={}
    for key,frames in exposures(models,cam):
        if key in active:
            initial,state,base=tr.anchors(frames,dict(cam))
            need(state is not None and base==models[key],'changed_reference')
            checked={}
            for (triple,mode),h in values.items():
                if key not in triple:
                    continue
                if isinstance(h,str):
                    checks[key,triple,mode]=(None,h)
                    continue
                try:
                    new=rescale(base,h,cam)
                    if h not in checked:
                        if initial.zones is not None:
                            initial.zones.disjoint(new)
                        checked[h]=duel_mv.validate(frames,state.chart,base,new,state.evidence,
                                                     state.proposal['method'])
                    need(new==checked[h],'inconsistent_challenge')
                    checks[key,triple,mode]=(new,'used')
                except measure.NUMERIC as exc:
                    checks[key,triple,mode]=(None,str(exc)[:80] or 'refused')
            need(tr.shape(state.proposal,cam)==base,'mutated_geometry')
            del initial,state
        del frames
    rows={}
    for uid,base in models.items():
        row=dict(refine=base,reason={})
        for mode in BRANCHES:
            if uid not in pick:
                local,why,all_three=None,'no_span',False
            else:
                t=pick[uid]
                local,why=checks[uid,t,mode]
                all_three=all(checks[u,t,mode][0] is not None for u in t)
            row[mode]=local if local is not None else base
            row['reason'][mode]=why
            joint=mode+'_joint'
            row[joint]=row[mode] if all_three else base
            row['reason'][joint]=why if why!='used' or all_three else 'other_veto'
        rows[uid]=row
    need(code==version() and ungraded() and reference()==(models,cam),'environment_changed')
    for mode in ARMS[1:]:
        print(mode,Counter(r['reason'][mode] for r in rows.values()))
    dest.mkdir(parents=True,exist_ok=False)
    save(dest/'prediction.json',dict(schema='independent_print_height_1',
         scope='e97_development_only',publishable=False,blind=False,
         operator_confirmed=False,accuracy_verified=False,board=False,control=PRIOR,
         source=code,arms=ARMS,rows=rows,checked=216,peak=room()))
    print('peak',room(),flush=True)


if __name__=='__main__':
    predict(*sys.argv[1:])
