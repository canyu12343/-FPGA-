"""Score only complete DEV ledgers, including rejected exposures and non-box controls."""
from entry_score import observation,inspect,table,check_id
from facet_predict import (NAMES,BENCH,pins,get,acquire,output,require,store,sha,Path,argparse,
                           SIZE,input_group,versions)


def gather(series,label):
    root,geom,proof=acquire(series)
    digest=pins()
    sealed=[]
    for k in range(SIZE[series]):
        path=output(root,k,label)
        data=get(path)
        streams,oldrows,source=input_group(root,geom,proof,series,k)
        require(data["development"] and not data["physical"] and data["source"]==source and
                data["streams"]==versions(streams) and data["pins"]==digest,"unsealed comparison")
        group=[]
        for a,r in zip(oldrows,data["rows"],strict=True):
            require(set(r["values"])==set(NAMES) and all(a[key]==r[key] for key in
                ("group","index","frame")),"crossed estimate")
            check_id(r["frame"],streams[r["group"]][0][r["index"]])
            for mode,v in r["values"].items():
                if not v.get("box"):continue
                require(not v["box"]["accuracy_verified"] and v["depth_proof"]["cells"]>=4 and
                    v["relief"]["cells"]>=4 and v["relief"]["wins"]>.5*v["relief"]["separated"],
                    "invalid measurement")
                if mode in BENCH:require(v["box"]==a["values"][mode]["box"],"post-hoc dimension change")
                else:require(v["lid"]["rear_cells"]>=2 and not v["inherited_dimensions"] and
                             not v["accuracy_verified"],"missing top support")
            group.append(dict(r,values=dict(r["values"],**{"old_"+x:a["values"][x] for x in BENCH})))
        sealed.append((sha(path),group))
    return root,proof,sealed


def score(series,label):
    root,proof,data=gather(series,label)
    rows=[]
    for _,group in data:
        for r in group:
            i,k=r["index"],r["group"]
            obj=observation(series,k,i,proof["camera"])
            item=dict(group=k,index=i,z=obj[1] if obj else 0,positive=bool(obj))
            for name,v in r["values"].items():
                item[name]=inspect(v,*obj) if obj else dict(returned=bool(v.get("box")),
                                    reason=v.get("reason"),ms=v.get("ms"))
            rows.append(item)
    report=table(rows,series)
    path=root/("facet_score_"+label+".json")
    checksum=store(path,dict(physical=False,development=True,inputs=[x for x,g in data],
           rows=rows,report=report,code=[sha(Path(__file__)),sha(Path(__file__).with_name("entry_score.py"))]),True)
    print("SCORED",checksum)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("series",choices=SIZE)
    p.add_argument("label")
    score(**vars(p.parse_args()))
