"""Geometry-only development stress. No real images, no validation draws.
The input Q6 is generated separately, so no row or disparity accuracy claim.
"""
from box_trial_refine_v10 import np,render,bf,base,ROOT,Path,datetime,hashlib,json,time,sources
from geometry_v10 import box_native_v10 as native
import cv2
def runlist():
    for name in ('print','side_blank','sparse','dim','distractor','no_object','single_face','no_return','right_occluded'):
        for a in (-44,-32,29,43):
            for z in (13.25,19.25,23.75):
                for k in (0,1):
                    yield name,dict(yaw=a,pitch=[-7.5,9][k],roll=[4.7,-6][k],valid=[.48,.35][k],
                        sigma=[.18,.21][k],whd=[(4.3,3.8,2.6),(6.9,3.9,1.81)][k],center=(.65,-.24,z))
def prepare(i,name,cfg):
    rng=np.random.default_rng(18425+i)
    q,pair,truth=render(**cfg,seed=i+134,front_only=(name=='single_face'),empty=(name=='no_object'))
    valid=q>0
    positive=name not in ('no_object','single_face','no_return','right_occluded')
    # Gray ramps and repeated ink strokes are an image-domain nuisance.
    # They are intentionally uncorrelated with the disparity solver.
    y,x=np.indices((240,320))
    shift=int(round(594/cfg['center'][2]/2))
    for j,im in enumerate(pair):
        p=(im>65)
        if name in ('print','dim','distractor','sparse','single_face','no_return','right_occluded'):
            x1=x+j*shift
            mask=p&(((x1%31==1)&(y%30<21))|((y%13<2)&(x1%29<20)))
            im[mask]=np.clip(im[mask].astype(float)-86,0,255)
        if name=='side_blank':im[(im>68)&(im<194)]=143
        envelope=np.clip(.8+.38*x/320-.16*y/240,.48,1.08)
        noise=2.5 if name!='dim' else 5.
        gain=(.35 if name=='dim' else 1.)*(1.-j*.13)
        img=im*envelope*gain+rng.normal(0,noise,im.shape)
        if name=='distractor':
            tile=(((x+j*5)//6+y//9)%2).astype(float)
            img[~p]+=tile[~p]*105
        if name=='right_occluded' and j:img[:]=42.
        pair[j]=cv2.GaussianBlur(np.clip(img,0,255).astype('u1'),(3,3),.59)
    if name=='sparse':q[rng.random(q.shape)<.48]=0
    if name in ('distractor','no_object','print','single_face','right_occluded'):
        active=(rng.random(q.shape)<(.29 if name=='distractor' else .08))&~valid
        uy,ux=np.indices(q.shape)
        wall=10+.0035*ux+.0065*uy+rng.normal(0,.17,q.shape)
        q[active]=np.rint(wall[active]*64).astype('u2')
    if name=='no_return':q[:]=0
    return q,pair,truth,positive
def inspect(i,n,opt):
    q,pair,t,positive=prepare(i,n,opt)
    a=time.perf_counter();f=bf.detect(q,*pair);ms=1000*(time.perf_counter()-a)
    row=dict(i=i,topic=n,positive=positive,params=opt,found=f is not None,full=False,ms=round(ms,2))
    if f is not None:
        r=f['side']
        row.update(full=bool(r and r['back']),edges=f['edges'],dims=f['lengths'],coverage=f["coverage"],
                   m=f['n'],refined=f['steps'],visible=f["visible"],side=r["n"] if r else 0,axis=f['axis'])
        if row["full"]:
            expect=np.sort(t['sz'])
            pred=np.sort(np.array(f['lengths']+[r['distance']]))
            row.update(z=r['distance'],err=float(np.max(np.abs(pred/expect-1))*100))
    return row
def score(rows):
    for key in sorted(set(r['topic'] for r in rows)):
        a=[r for r in rows if r['topic']==key]
        e=[r["err"] for r in a if r["full"]]
        print(key,'faces',sum(r["found"] for r in a),'closed',len(e),'of',len(a),
              'median/p90/max',np.percentile(e,[50,90,100]).round(2).tolist() if e else [],
              'err <5%',sum(v<5 for v in e))
    bad=[r["i"] for r in rows if not r["positive"] and r["full"]]
    print('negative false closures',bad,flush=True)
    assert not bad
def fingerprint():
    return dict(sources(),source=native.digest(Path(__file__)),native=native.digest(native.MODULE),cpp=native.digest(native.SOURCE))
if __name__=="__main__":
    assert native.attach()
    run=datetime.now().strftime("boxdev_%Y%m%d_%H%M%S_%f")
    print(run,flush=True)
    rows=[]
    src=fingerprint()
    for i,(name,cfg) in enumerate(runlist()):rows.append(inspect(i,name,cfg))
    assert len(rows)==216 and src==fingerprint()
    out=ROOT/'board_test_kit/results_v10'/(run+'.json')
    with out.open("x",encoding="utf-8")as w:json.dump(dict(source=src,synthetic=True,train=True,rows=rows),w,indent=2,allow_nan=False)
    print("SHA256",native.digest(out))
    score(rows)

