"""Controlled comparison only. No blind_eval paths or estimated labels."""
from shell_predict import (Path,sha,get,store,WORK,np,require,file,TAG,SOURCES,version,
                           INPUT_SHA,HD_INDEX,HD_LOG,argparse)
from contest_score import stats,metric,tables,read,LEVELS
from range_stream import folder,generated,fixture,recipe
from burst_stream import recipe as exposure


def freeze(tag):
    pin=version()
    results={}
    for key in SOURCES:
        p=file(key,tag)
        row=get(p)
        require(not row["physical"] and row["train_only"] and row["version"]==pin and
                row["sources"]==[INPUT_SHA,HD_INDEX,HD_LOG],"drifted")
        require(len(row["records"])==dict(vga=572,rtl=82,Range1=80,Burst1=480)[key],"incomplete")
        results[key]=dict(path=sha(p),items=row["records"])
    return results


def reference(key,stream):
    sweep=key.startswith("Range")
    d=folder(key)
    truth=[]
    for j in range(8 if sweep else 48):
        g=d/("group_%02d"%j)
        h=get(g/"summary.json")
        cam=h["inputs"]["camera"]
        for k,((name,mode,args),row) in enumerate(zip(
                (recipe if sweep else exposure)(j),h["frames"],strict=True)):
            with generated(name,args) as fixture_name:
                C,dims,_,_,_,empty=fixture.parameters(None,fixture_name)
            require(row["hash"]==sha(g/row["pixels"]),"image mutation")
            truth.append(dict(group=key,i=j*10+k,identity=row["hash"],z=args[3],
                    has=not empty and name!="cut",label=(name,),dims=dims,center=C,
                    true_B=cam["baseline_mm"],approx_h_px=float(cam["fy"]*dims[2]/C[2])))
    return truth


def row(source,x,key):
    v=source["views"][x]
    trial=dict(group=key,i=source["i"],source=source["key"],camera=source["cam"],ms=v["ms"])
    b=v.get("box")
    if not b:return dict(trial,reason=v["reason"])
    return dict(trial,dims=b["dims"],center=b["xyz"])


def study(groups,labels,prior):
    report={}
    for key,group in groups.items():
        baseline=[r for r in prior if r["group"]==key]
        target=[v for v in labels if v["group"]==key] if baseline else reference(key,group)
        est=group["items"]
        require(len(est)==len(target),"exposure count")
        rows={x:[row(v,x,key) for v in est] for x in TAG}
        if baseline:
            rows["existing"]=baseline
            for kind in TAG:
                # Diagnostic policies. Never choose from labelled errors.
                rows["supplement_"+kind]=[a if "dims" in a else b for a,b in zip(
                        baseline,rows[kind],strict=True)]
        summary={}
        for k,vals in rows.items():
            detailed=[metric(a,b) for a,b in zip(vals,target,strict=True)]
            measures={"all":stats(detailed),**{str(z):stats([r for r in detailed if r["z"]==z])
                      for z in LEVELS if any(r["z"]==z for r in detailed)}}
            if key.startswith("Burst"):
                measures["last"]=stats([r for r in detailed if r["i"]%10==8 and r["has"]])
            summary[k]=dict(scores=measures,detail=detailed)
            a=measures["all"]
            print(key,k,*(a[t] for t in ("fits","LWH","LWH_D","LWHV","over10","negative_outputs")),
                  [v["LWH_D"] for u,v in measures.items() if u!="all"],
                  (a["max_dimension_pct"] or [])[:2],(a["cost_ms"] or [])[:2])
        report[key]=dict(methods=summary,file=group["path"])
    return report


def score(tag):
    predictions=freeze(tag)
    report=study(predictions,read(),tables()["V10"])
    print(store(WORK/("binocular_summary_"+tag+".json"),
         dict(results=report,scorer=sha(Path(__file__)),physical=False,training_only=True),True))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("tag")
    score(p.parse_args().tag)
