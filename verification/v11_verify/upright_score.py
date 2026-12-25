"""Separate numerical scoring. No partial or reordered prediction ledgers."""
from entry_score import observation,inspect,table,check_id
from upright_predict import (NAMES,pins,get,acquire,output,require,store,sha,Path,argparse,
                             SIZE,intake,versions,plan)


def gather(series,label):
    root,geom,proof=acquire(series)
    digest=pins()
    sealed=[]
    for k in range(SIZE[series]):
        path=output(root,k,label)
        data=get(path)
        streams=intake(root,proof,k,series)
        require(data["development"] and not data["physical"] and
                data["streams"]==versions(streams) and data["pins"]==digest,"unsealed comparison")
        order=[a for _,cases in plan(series,k) for a in cases]
        for r,(g,i) in zip(data["rows"],order,strict=True):
            require(set(r["values"])==set(NAMES) and (r["group"],r["index"])==(g,i),"crossed estimate")
            check_id(r["frame"],streams[g][0][i])
            for mode,v in r["values"].items():
                if not v.get("box"):continue
                require(v["method"]==mode and not v["box"]["accuracy_verified"] and v["depth_proof"]["cells"]>=4
                    and v["relief"]["cells"]>=4 and v["relief"]["wins"]>.5*v["relief"]["separated"]
                    and v["lid"]["rear_cells"]>=2 and not v["inherited_dimensions"] and
                    not v["accuracy_verified"],"invalid result")
        sealed.append((sha(path),data["rows"]))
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
    path=root/("upright_score_"+label+".json")
    checksum=store(path,dict(physical=False,development=True,inputs=[x for x,g in data],
           rows=rows,report=report,code=[sha(Path(__file__)),sha(Path(__file__).with_name("entry_score.py"))]),True)
    print("SCORED",checksum)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("series",choices=SIZE)
    p.add_argument("label")
    score(**vars(p.parse_args()))
