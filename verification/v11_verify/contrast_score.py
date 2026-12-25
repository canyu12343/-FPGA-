"""Post-seal control comparison, overlap and parcel-specific visibility."""
from contrast_predict import (setup,dest,signature,path,source,record,get,store,sha,
    require,np,argparse,Path,SETS,NAMES)
from sector_score import truth,ROWS,RECIPES,sequence,generated,fixture
from functools import lru_cache

BITS=((np.arange(65536,dtype="i")[:,None]>>np.arange(len(NAMES)))&1).astype(float)


@lru_cache(maxsize=3)
def analytical(cam,card,spec):
    _,depth,overlap=truth(cam,card,spec)
    if card:
        object_pixels=depth<spec[0]
    else:
        tag,params=spec
        with generated(tag,params) as key:
            _,_,_,n,h,_=fixture.parameters(None,key)
        ground=h/np.maximum(.015,(ROWS-cam[3])/cam[1]*n[1]+n[2])
        object_pixels=depth<ground-1.e-5
    return cam[0]*cam[-1]/depth,overlap,object_pixels&overlap


def sample(bits,delta,region):
    # Retain counts at both thresholds. A mask cannot create a correct
    # sample or change q. All missing measurements stay in the denominator.
    valid=np.flatnonzero(bits&region)
    words=bits.ravel()[valid]
    d=delta.ravel()[valid]
    e=np.abs(d)
    size=int(region.sum())
    hist=lambda w:np.bincount(words,weights=w,minlength=65536)
    a=np.stack((hist(None),hist(e>1.),hist(e),hist(e<=.1),hist(d),hist(e<=.0625)))
    k=np.flatnonzero(a[0])
    out=a[:,k]@BITS[k]
    return dict(total=size,stat=out.T.tolist())


def combine(items):
    items=list(items)
    N=sum(v["total"] for v in items)
    data=np.sum([v["stat"] for v in items],axis=0)
    out={}
    for key,(n,b,e,good,signed,narrow) in zip(NAMES,data,strict=True):
        out[key]=dict(u=int(n),bad=int(b),accurate=int(good),overlap=N,
           coverage=100.*n/max(1,N),bad_pct=100.*b/max(1.,n),
           mae=e/max(1.,n),bias=signed/max(1.,n),good_pct=100.*good/max(1,N),
           strict_pct=100.*narrow/max(1,N))
    return out


def score(key,tag):
    setup()
    src=dest(key,tag)
    dst=path(key)/("contrast_score_"+tag+".json")
    s=get(src)
    n,m=SETS[key]
    require(not dst.exists() and s["code"]==signature() and s["development"] and not s["physical"]
            and s["methods"]==list(NAMES) and len(s["groups"])==n,"unsealed input")
    rows=[]
    for k,rec in enumerate(s["groups"]):
        g=path(key)/("group_%02d"%k)
        p=g/"summary.json"
        require(rec["source"]==sha(p) and len(rec["rows"])==m,"stale prediction")
        inputs=get(p)
        c=inputs["inputs"]["camera"]
        require(c["d_cx"]==0,"unexpected offset")
        cam=tuple(c[name] for name in ("fx","fy","cx","cy","baseline_mm"))
        specs=sequence() if key=="Hazard1" else ((t,a) for t,_,a in RECIPES[key](k))
        for j,(x,b,spec) in enumerate(zip(inputs["frames"],rec["rows"],specs,strict=True)):
            a=source(g,x)
            bits,r=record(a)
            require(b==dict(frame=x["seq"],pixel=x["hash"],**r),"different mask")
            disparity,visible,parcel=analytical(cam,key=="Hazard1",spec)
            delta=a["disp_q"]/64.-disparity
            rows.append(dict(group=k,index=j,checked=r["n"],scene=sample(bits,delta,visible),
                        foreground=sample(bits,delta,parcel)))
        if not (k+1)%4:print("SCORED",key,k+1,flush=True)
    report={f:combine(row[f] for row in rows) for f in ("scene","foreground")}
    totals=np.sum([r["checked"] for r in rows],axis=0).tolist()
    print("COMPLETE",key,totals,store(dst,dict(orig=sha(src),code=sha(Path(__file__)),
        geometry=sha(Path(__file__).with_name("sector_score.py")),
        checked=totals,report=report,trials=rows,physical=False),True),flush=True)


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("label")
    cli.add_argument("series",nargs="+",choices=list(SETS))
    a=cli.parse_args()
    for s in a.series:score(s,a.label)
