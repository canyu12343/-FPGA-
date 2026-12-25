"""Score the 16 measured-pixel apertures. Same ground truth as contrast_score.py."""
from dense_predict import (dest,signature,path,source,record,get,store,sha,require,np,
                           argparse,Path,SETS,NAMES)
import contrast_score as shared


def merge(rows):
    # Both methods use an unsigned 16-bit visibility mask. Keep bit order.
    a=shared.combine(rows)
    require(len(NAMES)==16==len(shared.NAMES),"mask width")
    return {k:a[j] for k,j in zip(NAMES,shared.NAMES,strict=True)}


def score(key,tag):
    src=dest(key,tag)
    dst=path(key)/("dense_score_"+tag+".json")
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
        specs=shared.sequence() if key=="Hazard1" else ((t,a) for t,_,a in shared.RECIPES[key](k))
        for j,(x,b,spec) in enumerate(zip(inputs["frames"],rec["rows"],specs,strict=True)):
            a=source(g,x)
            bits,r=record(a)
            require(b==dict(frame=x["seq"],pixel=x["hash"],**r),"different mask")
            disparity,visible,parcel=shared.analytical(cam,key=="Hazard1",spec)
            delta=a["disp_q"]/64.-disparity
            fB=cam[0]*cam[-1]
            active=visible&(disparity>=fB/3000.)&(disparity<=fB/500.)
            rows.append(dict(group=k,index=j,scene=shared.sample(bits,delta,visible),
                  foreground=shared.sample(bits,delta,parcel),working=shared.sample(bits,delta,active)))
        if not (k+1)%4:print("SCORED",key,k+1,flush=True)
    report={f:merge(row[f] for row in rows) for f in ("scene","foreground","working")}
    baseline=get(path(key)/("contrast_score_"+tag+".json"))["report"]
    for name in ("scene","foreground"):
        for x,y in zip(NAMES[:3],("native","confirmed","peak"),strict=True):
            left,right=report[name][x],baseline[name][y]
            require(set(left)==set(right) and all(abs(left[k]-right[k])<1.e-6 for k in left),
                "baseline drift")
    print("COMPLETE",key,store(dst,dict(orig=sha(src),code=sha(Path(__file__)),
        geometry={p:sha(Path(__file__).with_name(p)) for p in
                  ("contrast_score.py","sector_score.py")},
        report=report,trials=rows,physical=False),True),flush=True)


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("label")
    cli.add_argument("series",nargs="+",choices=list(SETS))
    a=cli.parse_args()
    for s in a.series:score(s,a.label)
