"""Paired end-to-end geometry test. No stored images or external files.

First choose all C commands without any outcome. Then project two noisy eyes,
re-estimate the side lengths from scratch, compare all the same independent
trials and include failures in the denominator. This is not a stereo matcher.
"""
import hashlib
from collections import Counter,defaultdict
import json
import time
from pathlib import Path
import sys
SEALED = __name__=='__main__' and '--from-plan' in sys.argv
if SEALED:
    from minimal.runtime import start,room
    start()
    from minimal.geometry import cases,step,np
else:
    from begin import start,room
    if __name__=='__main__':
        start()
    from route import p,cases,step,pair,np
from independent import project,fit

NOISE_PX=(.35,.70)
REPEAT=32


def journal(name):
    """Optional small local journal for a workstation shared with other jobs."""
    if '--resume' not in sys.argv:
        return None
    root=Path(__file__).resolve().parents[3]
    if not (root/'.git').exists():
        raise SystemExit('repository root required')
    target=root/'.sim_out'/'v20'/'active_edge'
    target.mkdir(parents=True,exist_ok=True)
    src=root/'software'/'host_pc'/'geometry_v11'
    test=Path(__file__).resolve().parent
    if SEALED:
        # Once the whole command list is sealed, this stage uses only
        # the numerical sources and never loads the workstation.
        items=[test/'challenge.py',test/'independent.py',*sorted((test/'minimal').glob('*.py'))]
    else:
        items=list(test.glob('*.py'))+[test.parent/'tour'/'test_arc.py',
                test.parent/'vantage'/'test_vantage.py']+list(src.rglob('*.py'))
    digest=hashlib.sha256()
    for path in sorted(items):
        digest.update(str(path.relative_to(root)).encode())
        digest.update(hashlib.sha256(path.read_bytes()).digest())
    return target/(name+'-'+digest.hexdigest()+'.jsonl')


def previous(path):
    if path and path.exists():
        with path.open(encoding="ascii") as source:
            for i,line in enumerate(source):
                row=json.loads(line)
                if row[0]!=i:
                    raise ValueError('journal order')
                yield row[1]


def record(path,i,row):
    if path:
        with path.open("a",encoding="ascii") as out:
            out.write(json.dumps([i,row],allow_nan=False,separators=(',',':'))+'\n')
        if (i+1)%32==0:
            print(path.name.split('-')[0],i+1,flush=True)


def seal():
    if SEALED:
        i=sys.argv.index('--from-plan')
        binding,key=sys.argv[i+1:]
        if (not all(len(k)==64 and all(c in '0123456789abcdef' for c in k) for k in (binding,key))
                or '--resume' not in sys.argv):
            raise SystemExit('use --resume --from-plan SOURCE_SHA256 PLAN_SHA256')
        path=journal('plans').with_name('plans-'+binding+'.jsonl')
        groups=list(previous(path))
        log=[row for g in groups for row in g]
        if (len(groups)!=168 or not log or
                hashlib.sha256(json.dumps(log,separators=(',',':')).encode()).hexdigest()!=key):
            raise SystemExit('wrong command list')
        print('sealed',key,len(log),flush=True)
        return log
    log=[]
    tested=Counter()
    path=journal('plans')
    if path:
        print('source',path.stem.split('-')[-1],flush=True)
    saved=list(previous(path))
    for index,(cam,a) in enumerate(cases()):
        room()
        if index<len(saved):
            log.extend(saved[index])
            continue
        start=len(log)
        for mode in (False,True):
            try:
                src=pair(cam,a,mode)
            except ValueError:
                src=None
            if not src:
                continue
            state,receipt,_,prior,_=src
            commands=[]
            for axis in 'LWH':
                picked,msg=p.refocus(state,receipt,cam,prior,axis,printed=mode)
                assert picked.target.receipt()==msg['next_view']
                assert picked.target.tolerance==state.target.tolerance
                commands.append(picked.target.turn)
            log.append((index,mode,prior.turn,state.target.turn,state.target.tolerance,commands))
        record(path,index,log[start:])
    tested['attempted']=2*(index+1)
    tested['paired']=len(log)
    tested['moved']=sum(int(t!=row[3]) for row in log for t in row[-1])
    digest=hashlib.sha256(json.dumps(log,separators=(',',':')).encode()).hexdigest()
    print('plans',digest,dict(tested),flush=True)
    return log


def noise(index,sigma,n):
    rng=np.random.default_rng(30122026+index)
    return sigma*rng.normal(size=(n,2,8,2))


def observe(cam,vertices,errors):
    # Match no hidden corners. Determine visibility by direct ray/plane
    # signs in BOTH eyes, independent of the ranking code.
    origin=np.array([[0.,0.,0.],[cam['baseline_mm'],0.,0.]])
    visible=set()
    for axis in (1,2,4):
        u=vertices[axis]-vertices[0]
        for bit in (0,axis):
            normal=u if bit else -u
            if ((origin-vertices[bit])@normal>0).all():
                visible.update(k for k in range(8) if k&axis==bit)
    ids=sorted(visible)
    if len(ids)<6:
        return np.full((len(errors),3),np.nan)
    image=project(vertices[None,ids,:],cam)+errors[:,:,ids]
    return fit(image,ids,cam)


def results(plans):
    objects=list(cases())
    import base64,zlib
    key=hashlib.sha256(json.dumps(plans,separators=(',',':')).encode()).hexdigest()
    path=journal('pairs-'+key)
    stored=iter(previous(path))
    for number,(index,mode,b,old,tol,commands) in enumerate(plans):
        cam,a=objects[index]
        cached=next(stored,None)
        encoded=[]
        def values(row):
            for k,chosen in enumerate(commands):
                yield cam['width'],mode,sigma,k,old!=chosen,row[old],row[chosen]
        B=step(a,cam,b)
        for level,sigma in enumerate(NOISE_PX):
            if cached is not None:
                saved={int(t):np.frombuffer(zlib.decompress(base64.b64decode(blob)),
                       '<f8').reshape(REPEAT*3,4) for t,blob in cached[level].items()}
                yield from values(saved)
                continue
            # Identical pixel perturbations in both arms. Recompute visits A and
            # B in the independent detector, never import the model or answer.
            h=index*100+int(mode)*10
            common=[observe(cam,xyz,noise(h+i,sigma,REPEAT*3)) for i,xyz in enumerate((a,B))]
            C={}
            for j,offset in enumerate((-tol,0,tol)):
                newnoise=noise(h+j+2,sigma,REPEAT)
                for t in sorted(set(commands+[old])):
                    C[j,t]=observe(cam,step(B,cam,t+offset),newnoise)
            # The ruler is used only for scoring, after both arms are locked.
            base=np.linalg.norm(a[[2,4,1]]-a[0],axis=1)
            scale=np.array([base[0],base[1],base[2]])
            by_turn={}
            for t in sorted(set(commands+[old])):
                last=np.vstack([C[j,t] for j in range(3)])
                final=np.median(np.stack([*common,last]),axis=0)
                edge=abs(final/scale-1)*100
                volume=abs(np.prod(final/scale,axis=1)-1)*100
                by_turn[t]=np.column_stack((edge,volume))
            if path:
                encoded.append({t:base64.b64encode(zlib.compress(arr.astype('<f8').tobytes(),1)
                                    ).decode('ascii') for t,arr in by_turn.items()})
            yield from values(by_turn)
        if cached is None:
            record(path,number,encoded)
        room()


def summary(data):
    x=np.concatenate(data)
    out=[]
    for arm in (0,1):
        p=x[:,arm]
        finite=np.isfinite(p).all(1)
        q=p[finite]
        # This is a paired optics challenge at fixed 2%, not a claim
        # about any real range band or contest performance.
        line=dict(n=len(p),lost=int((~finite).sum()),axis=int((q[:,0]<2).sum()),
                  sides=int((q[:,1]<2).sum()),four=int((q[:,2]<2).sum()))
        if len(q):
            line.update(med=round(float(np.median(q[:,0])),4),
                        p90=round(float(np.percentile(q[:,0],90)),4),
                        worst90=round(float(np.percentile(q[:,1],90)),4))
        out.append(line)
    for i,key in enumerate(('axis','sides','four')):
        ok=(x[:,:,i]<2.) & np.isfinite(x).all(axis=2)
        change=ok.astype(int)[:,1]-ok.astype(int)[:,0]
        # Nonindependent noise trials. Also report net direction by command.
        totals=change.reshape(len(data),-1).sum(1)
        out.append((key,int((change>0).sum()),int((change<0).sum()),
                    int((totals>0).sum()),int((totals<0).sum())))
    return out


def compare():
    g=defaultdict(list)
    t=time.perf_counter()
    fixed=seal()
    if '--plan-only' in sys.argv:
        if SEALED or '--resume' not in sys.argv:
            raise SystemExit('use --resume --plan-only')
        return
    for res,mode,noise,k,changed,old,new in results(fixed):
        record=np.stack([np.column_stack((a[:,k],a[:,:3].max(1),a.max(1))) for a in (old,new)],1)
        g['all'].append(record)
        if changed:
            for group in ('changed','LWH'[k],str(res),str(noise),'print' if mode else 'plain'):
                g[group].append(record)
    for k,rows in g.items():
        print(k,*summary(rows))
    print('elapsed_s',round(time.perf_counter()-t,2),room())


if __name__=='__main__':
    compare()
