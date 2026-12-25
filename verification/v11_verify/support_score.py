"""Compare downstream measurements, as opposed to a precision-only disparity score."""
from support_predict import path,version,model,sha,Path,get,store,require,WORK,np,argparse
from shell_score import reference,metric,read,stats,LEVELS


def load_trials(key,label,total):
    pin=version()
    collection=[]
    hashes=[]
    for i in range(total):
        f=path(key,label,i,total)
        a=get(f)
        require(not a["physical"] and a["development"] and a["version"]==pin,"wrong source")
        collection.extend(a["rows"])
        hashes.append(sha(f))
    return sorted(collection,key=lambda v:v["i"]),hashes


def summarize(rows):
    base=model.METHODS[0]
    out={}
    for name in model.METHODS:
        meta=stats([r[name] for r in rows])
        success=lambda a:bool(a.get("size_d"))
        meta.update(volume=sum(success(r[name]) and r[name]["vol_ok"] for r in rows),
                    gained=sum(success(r[name]) and not success(r[base]) for r in rows),
                    lost=sum(success(r[base]) and not success(r[name]) for r in rows),
                    retained=np.median([r[name]["pixels"] for r in rows]).item())
        out[name]=meta
    return out


def score(key,label,total):
    predictions,pin=load_trials(key,label,total)
    if key in ("vga","rtl"):
        truth=sorted([t for t in read() if t["group"]==key],key=lambda t:t["i"])
    else:
        truth=reference(key,None)
        if key=="Burst1":truth=[v for v in truth if v["i"]%10==8]
    cases=[]
    for v,t in zip(predictions,truth,strict=True):
        require(v["i"]==t["i"] and v["hash"]==t["identity"],"wrong image")
        values={}
        for name,r in v["views"].items():
            b=r.get("box")
            model0=dict(source=v["hash"],i=v["i"],group=key,camera=v["cam"],ms=r["ms"])
            if b:model0.update(dims=b["dims"],center=b["xyz"])
            else:model0.update(reason=r.get("reason") or "no_box")
            values[name]=dict(metric(model0,t),pixels=r["pixels"])
        cases.append(dict(i=v["i"],z=t["z"],**values))
    bands={str(z):summarize([r for r in cases if r["z"]==z]) for z in LEVELS
           if any(r["z"]==z for r in cases)}
    result=summarize(cases)
    for k,w in result.items():
        print(key,k,*(w[p] for p in ("positive","negative","fits","LWH_D","volume",
                  "over10","negative_outputs","gained","lost","retained")),
                  [r[k]["LWH_D"] for r in bands.values()],w["max_dimension_pct"],w["cost_ms"])
    dst=WORK/("support_score_%s_%s.json"%(key,label))
    print("SCORED",store(dst,dict(source=pin,code=sha(Path(__file__)),summary=result,
                                 bands=bands,records=cases,physical=False),True))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("key")
    p.add_argument("label")
    p.add_argument("total",type=int)
    score(**vars(p.parse_args()))
