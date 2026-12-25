"""Compare one-shot and continuous modes. Replacement objects break old tracks."""
from collections import Counter
from handling_score import get,store,sha,require,Path,np,folder,argparse,source,inputs,compare,table
from warm_predict import pins,bench_monitor
from geometry_v11 import bench_continuity as bc


def audit(values,a,empty):
    seed=None
    previous=a["rows"].index(empty)
    for r in values:
        v=r["value"]
        i=r["idx"]
        require(v["frame"]==a["rows"][i] and v["inherited_dimensions"] is False and
                v["accuracy_verified"] is False and i>previous,"wrong frame")
        previous=i
        if not v.get("box"):
            seed=None
            continue
        if v["route"]=="cold":seed=v["frame"]
        require(v["empty"]==empty and v["source_frame"]==seed and v["depth_proof"]["cells"]>=4 and
                bench_monitor.confirmed(v["solid"]),"unverified measurement")


def run(name,label):
    require(name in ("Handle1","Move1") and label.isalnum(),"setup")
    root=folder(name)
    _,_,short=source(root)
    old=inputs(root,"A",short)
    versions=pins()
    sealed=[]
    method=None
    for k,(tag,a) in enumerate(old):
        p=root/("group_%02d"%k)/("warm_"+label+".json")
        b=get(p)
        start=b["first"]
        if method is None:method=(b["method"],b["stride"])
        require(b["pins"]==versions and b["parent"]==tag and b["development"] and not b["physical"]
                and b["input"]==a["input"] and start==a["started"] and b["empty"]==a["rows"][0 if short else 7]
                and method==(b["method"],b["stride"]) and [v["idx"] for v in b["rows"]]
                ==list(range(start,len(a["rows"]),b["stride"])),"stale prediction")
        audit(b["rows"],a,b["empty"])
        sealed.append((sha(p),b))
    rows={"seed":[],"move":[],"hold":[]}
    times={}
    reasons=Counter()
    for k,((_,a),(_,b)) in enumerate(zip(old,sealed,strict=True)):
        control=bc.Confirm(a["cam"],b["empty"])
        for r in b["rows"]:
            idx=r["idx"]
            item=r["value"]
            result=control.apply(item)
            phase="seed" if idx==b["first"] else "hold" if not short and 32<=idx<=39 else "move"
            if result.get("box"):
                require(result["frame"]==item["frame"] and result["box"]==item["box"],"altered dimensions")
                times.setdefault(result["route"],[]).append(result["ms"])
            else:reasons[result.get("reason")]+=1
            record=compare(k,idx,short,a,dict(immediate=item,confirmed=result))
            rows[phase].append(record)
    reports={k:table(v,k) for k,v in rows.items() if v}
    perf={k:[len(v),*np.percentile(v,[50,95]).round(3).tolist()] for k,v in times.items()}
    print("accepted_route_ms",perf,"rejected",dict(reasons))
    rec=dict(method=method,reports=reports,rows=rows,physical=False,development=True,ms=perf,
            sources=[t for t,_ in sealed],code={p.name:sha(p) for p in (Path(__file__),Path(bc.__file__))})
    print("SCORED",store(root/("warm_score_"+label+".json"),rec,True))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("name")
    p.add_argument("label")
    run(**vars(p.parse_args()))
