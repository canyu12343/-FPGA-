"""Join sealed cold-start estimates. No decisions depend on a dimension or label."""
from cold_stereo_predict import (pins,acquire,sources,get,sha,require,store,output,
                versions,model,policy,Path,argparse,plan,SIZE)
from parcel_score import projected_target,check_id,inspect,table


def alternatives(before,views):
    primary=views["native"]
    selected,key=policy.decide(primary,views.get,"rescue")
    needed=policy.allowed(primary,"rescue")
    elapsed=primary["ms"]+(views["quality"]["ms"] if needed else 0.)
    repeat=dict(selected,ms=elapsed,retry=needed,selected=key)
    first=before["route"]
    def fallback(a,b):
        if a.get("box"):return a
        return dict(b,ms=a["ms"]+b["ms"],retry=True)
    return dict(views,rigid=repeat,carton=first,prefer_rigid=fallback(repeat,first),
                prefer_carton=fallback(first,repeat))


def gather(series,label):
    root,geom,proof=acquire(series)
    frozen=pins()
    ledgers=[]
    for k in range(SIZE[series]):
        streams,baseline,source=sources(root,proof,series,k)
        path=output(root,k,label)
        raw=get(path)
        require(raw["pins"]==frozen and raw["parent"]==source and raw["streams"]==versions(streams)
             and raw["development"] and not raw["physical"],"changed study")
        rows=[]
        all_cases=[v for _,cases in plan(series,k) for v in cases]
        for (g,i),a,b in zip(all_cases,baseline,raw["rows"],strict=True):
            require(a["frame"]==b["frame"] and (g,i)==(b["group"],b["index"]) and
                    set(b["values"])==set(model.METHODS),"incomplete study")
            check_id(b["frame"],streams[g][0][i])
            views=alternatives(a["values"],b["values"])
            for v in views.values():
                if not v.get("box"):continue
                require(v["box"]["accuracy_verified"] is False and
                        policy.checked(v) and v["surface"]["found"],"ineligible model")
            rows.append((g,i,views))
        ledgers.append((sha(path),rows))
    return root,proof,ledgers


def score(series,label):
    root,proof,ledgers=gather(series,label)
    rows=[]
    for _,group in ledgers:
        for g,i,views in group:
            obj=projected_target(series,g,i,proof["camera"])
            item=dict(group=g,index=i,z=obj[1] if obj else 0,positive=bool(obj))
            for key,v in views.items():
                res=inspect(v,*obj) if obj else dict(returned=bool(v.get("box")),
                          reason=v.get("reason"),ms=v.get("ms"))
                item[key]=dict(res,retry=v.get("retry",False),selected=v.get("selected"))
            rows.append(item)
    report=table(rows,series)
    print("SCORED",store(root/("cold_stereo_score_"+label+".json"),
        dict(development=True,physical=False,inputs=[tag for tag,r in ledgers],rows=rows,report=report,
            code={name:sha(Path(__file__).with_name(name)) for name in
                 ("cold_stereo_score.py","parcel_score.py","entry_score.py","range_score.py")}),True))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("series",choices=SIZE)
    p.add_argument("label")
    score(**vars(p.parse_args()))
