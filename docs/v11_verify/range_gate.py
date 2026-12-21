"""Apply the workstation's geometric checks to previously sealed synthetic predictions.

One independent exposure per angle. There is no 8-frame stationarity test or
operator latency in this engineering sweep. A solver rejection counts as failure.
"""
from range_predict import (deps,restore,folder,identity,m,Path,require,sha,get,store,N)
from range_score import (read,summary,TARGET)
from geometry_v11 import fixed_session as fs
import argparse


def decisions(folder,series,geom):
    predictions=get(folder/("predictions_"+series+".json"))
    summary=folder/"summary.json"
    src=get(summary)
    require(predictions["synthetic"] and predictions["code"]==deps() and
            predictions["provenance"]==sha(summary) and src["inputs"]["generated_in_memory"]
            and not src["inputs"]["physically_captured"],"source changed")
    out=[]
    cam=m.camera(geom)
    for i,(metadata,r) in enumerate(zip(src["frames"],predictions["results"],strict=True)):
        require(i==r["i"] and metadata["hash"]==r["source"],"observation changed")
        f=restore(folder,metadata,geom)
        data=m.planes(f)
        res=r["estimates"]
        if "fixed" not in res:
            out.append({})
            previous=None
            ref_issue=bool(m.describe(f)["dim"])
            for eye in data[:2]:
                ref_issue|=bool(eye.std()<=4 or (eye>=250).mean()>=.15)
            continue
        v=res["fixed"]
        fixed="no_fit"
        try:
            if ref_issue or m.describe(f)["dim"]:fixed="lighting"
            elif v.get("box"):
                fs.verify_box(v,data,cam)
                fixed=""
        except m.NUMERIC as e:fixed=str(e)
        result={"fixed":fixed}
        if "pair" in res:
            item=res["pair"]
            before,prior,first=previous
            try:
                if fixed or first:issue="single_unavailable"
                elif not item.get("box"):issue="no_fit"
                else:
                    fs.verify_pair(before,v,item,prior,data,cam)
                    issue=""
            except m.NUMERIC as e:issue=str(e)
            result.update(pair=issue)
        previous=(v,data,fixed)
        out.append(result)
    require(len(out)==N,"incorrect size")
    return out


def evaluate(tag,series,groups):
    base=folder(tag)
    src=get(base/"group_00"/"summary.json")
    _,_,geom,_,_,proof=identity(src["inputs"]["key"])
    checks={}
    for k in groups:
        root=base/("group_%02d"%k)
        require(get(root/"summary.json")["inputs"]==proof,"different source")
        checks[k]=decisions(root,series,geom)
    rows=read(base,groups,series)
    for r in rows:
        for name,issue in checks[r["group"]][r["row"]].items():
            rec=r["results"]
            rec[name+"_checked"]=dict(reason=issue) if issue else dict(rec[name])
    def show(row):
        a=summary(row)["performance"]
        for k in ("fixed_checked","pair_checked"):
            t=a[k]
            print(k,t["joint"],"/",t["n"],"returned",t["returned"],"false",t["false_box"],"/",t["negatives"],t["reasons"])
        return a
    table={}
    for z in TARGET:
        sub=[r for r in rows if r["distance"]==z]
        if sub:
            print(z)
            table[str(z)]=show(sub)
    print("all")
    result=dict(synthetic=True,stationarity_tested=False,by_distance=table,summary=show(rows),
        judge=sha(Path(fs.__file__)),scorer=sha(Path(__file__)),predictions=sorted(set(r["pin"] for r in rows)))
    print(store(base/("gates_"+series+"_"+"".join(str(g) for g in groups)+".json"),result,True))

if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("tag")
    ap.add_argument("series")
    ap.add_argument("--groups",type=int,nargs="+",choices=range(8),default=list(range(8)))
    a=ap.parse_args()
    require(a.series.isalnum() and len(set(a.groups))==len(a.groups),"source")
    evaluate(a.tag,a.series,a.groups)
