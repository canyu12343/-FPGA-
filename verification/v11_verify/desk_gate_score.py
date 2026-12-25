"""Score only complete DEV ledgers, including rejected exposures and non-box controls."""
from entry_score import observation,inspect,table,check_id
from desk_gate_predict import (NAMES,BASE,pins,get,acquire,output,require,store,sha,Path,argparse,
                           SIZE,input_group,versions,tiles,wall,optics)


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
                require(not v["box"]["accuracy_verified"] and v["depth_proof"]["cells"]>=4,
                        "invalid measurement")
                parent,method=mode.split("_")
                require(v["box"]==a["values"][parent]["box"],"geometry changed")
                if method=="combined":
                    require(v["proof"]["kind"] in ("point","wall","patches"),"proof type")
                    method=v["proof"]["kind"]
                if method=="point":
                    require(v["proof"]["cells"]>=4 and v["proof"]["wins"]>.5*v["proof"]["separated"],
                            "point witness")
                else:
                    check={"tiles":tiles.accept,"local":tiles.accept,"optical":optics.accept,
                           "wall":wall.accept,"patches":wall.spread}[method]
                    require(check(v["proof"]),"insufficient support")
            group.append(dict(r,values=dict(r["values"],**{"old_"+x:a["values"][x] for x in BASE})))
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
                if name in NAMES:item[name].update(proof=v.get("proof"),gate_ms=v.get("gate_ms"))
            rows.append(item)
    report=table(rows,series)
    path=root/("desk_gate_score_"+label+".json")
    checksum=store(path,dict(physical=False,development=True,inputs=[x for x,g in data],
           rows=rows,report=report,code=[sha(Path(__file__)),sha(Path(__file__).with_name("entry_score.py"))]),True)
    print("SCORED",checksum)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("series",choices=SIZE)
    p.add_argument("label")
    score(**vars(p.parse_args()))
