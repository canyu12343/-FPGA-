"""Post-seal metrics, without dropping failures, swap controls or acquisition time."""
from collections import Counter
from handling_score import get,store,sha,require,Path,np,folder,argparse,source,inputs,compare,table
from verified_predict import pins,monitor,vote


def evaluate(name,label):
    require(name in ("Handle1","Move1") and label.isalnum(),"setup")
    root=folder(name)
    _,_,short=source(root)
    old=inputs(root,"A",short)
    versions=pins()
    sealed=[]
    method=None
    for k,(tag,a) in enumerate(old):
        path=root/("group_%02d"%k)/("verified_"+label+".json")
        v=get(path)
        first=v["first"]
        if method is None:method=(v["mode"],v["stride"])
        require(v["pins"]==versions and v["parent"]==tag and not v["physical"] and v["development"] and
            v["input"]==a["input"] and v["empty"]==a["rows"][0 if short else 7] and
            first==a["started"] and method==(v["mode"],v["stride"]) and
            [r["idx"] for r in v["rows"]]==list(range(first,len(a["rows"]),v["stride"])),"not sealed")
        sealed.append((sha(path),v))
    records={"seed":[],"move":[],"hold":[]}
    support=Counter()
    for k,((_,a),(_,b)) in enumerate(zip(old,sealed,strict=True)):
        for row in b["rows"]:
            idx,v=row["idx"],row["v"]
            require(v["frame"]==a["rows"][idx] and v["empty"]==b["empty"] and
                v["accuracy_verified"] is v["inherited_dimensions"] is False,"wrong exposure")
            if v.get("box"):
                require(v["associated"] and monitor.confirmed(v["solid"]) and
                    vote.validated(v["depth_proof"],v["solid"]) and
                    v["source_frame"] in a["rows"][b["first"]:idx+1:b["stride"]],"bad proof")
                support[v["depth_proof"].get("basis","native")]+=1
            part="seed" if idx==b["first"] else "hold" if not short and 32<=idx<=39 else "move"
            records[part].append(compare(k,idx,short,a,dict(verified=v)))
    reports={k:table(v,k) for k,v in records.items() if v}
    print("basis",dict(support))
    result=dict(method=method,reports=reports,rows=records,basis=dict(support),physical=False,development=True,
        sources=[s for s,_ in sealed],code=sha(Path(__file__)))
    print("SCORED",store(root/("verified_score_"+label+".json"),result,True))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("name")
    p.add_argument("label")
    evaluate(**vars(p.parse_args()))
