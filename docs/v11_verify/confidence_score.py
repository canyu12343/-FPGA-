"""Post-seal comparisons for independent cold measurements. No cross-frame pooling."""
from handling_score import get,store,sha,require,Path,np,folder,argparse,source,inputs,compare,table
from confidence_predict import pins,gate,dc,monitor


def evaluate(name,label):
    require(name in ("Handle1","Move1") and label.isalnum(),"series")
    root=folder(name)
    _,_,short=source(root)
    previous=inputs(root,"A",short)
    code=pins()
    sealed=[]
    for k,(digest,a) in enumerate(previous):
        path=root/("group_%02d"%k)/("confidence_"+label+".json")
        obj=get(path)
        start=obj["first"]
        require(obj["pins"]==code and obj["parent"]==digest and obj["development"] and not obj["physical"]
             and obj["input"]==a["input"] and start==a["started"] and len(obj["rows"])+start==len(a["rows"])
             and obj["empty"]==a["rows"][0 if short else 7],"unsealed candidate")
        sealed.append((sha(path),obj))
    rows={"seed":[],"move":[],"hold":[]}
    for k,((_,a),(_,obj)) in enumerate(zip(previous,sealed,strict=True)):
        old=gate.Confirm(a["cam"],obj["empty"])
        current=gate.Confirm(a["cam"],obj["empty"])
        for i,v in enumerate(obj["rows"],obj["first"]):
            require(v["frame"]==a["rows"][i] and v["empty"]==obj["empty"] and
                    not v["accuracy_verified"] and not v["inherited_dimensions"],"bad identity")
            if v.get("box"):
                require(v["source_frame"]==v["frame"] and v["stats"]["converged"] and
                    monitor.confirmed(v["solid"]) and dc.validated(v["depth_proof"],v["solid"]),"bad proof")
            baseline=v
            if v.get("depth_proof",{}).get("basis")=="textured":
                baseline=dict(frame=v["frame"],reason="depth_conflict",ms=v["ms"])
            values=dict(native=old.apply(baseline),stratified=current.apply(v))
            phase="seed" if i==obj["first"] else "hold" if not short and 32<=i<=39 else "move"
            rows[phase].append(compare(k,i,short,a,values))
    reports={k:table(v,k) for k,v in rows.items() if v}
    rec=dict(reports=reports,rows=rows,physical=False,development=True,
             sources=[d for d,_ in sealed],code=sha(Path(__file__)))
    print("SCORED",store(root/("confidence_score_"+label+".json"),rec,True))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("name")
    p.add_argument("label")
    evaluate(**vars(p.parse_args()))
