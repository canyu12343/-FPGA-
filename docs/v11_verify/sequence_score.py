"""Report all movements, replacements and withdrawals, including cold-start losses."""
from handling_score import (get,store,sha,require,Path,np,folder,argparse,source,inputs,compare,table)
from sequence_predict import pins,MODES


def evaluate(name,label):
    require(name in ("Handle1","Move1") and label.isalnum(),"series")
    root=folder(name)
    _,_,short=source(root)
    old=inputs(root,"A",short)
    code=pins()
    blocks=[]
    for k,(tag,a) in enumerate(old):
        g=root/("group_%02d"%k)
        path=g/("sequence_"+label+".json")
        b=get(path)
        begin=b["first"]
        require(b["pins"]==code and b["parent"]==tag and b["development"] and not b["physical"]
            and b["input"]==a["input"] and begin==a["started"] and b["start"]["frame"]==a["rows"][begin]
            and len(b["rows"])==len(a["rows"])-begin-1,"stale prediction")
        blocks.append((sha(path),b))
    ledgers={"seed":[],"move":[],"hold":[]}
    for k,((_,a),(_,b)) in enumerate(zip(old,blocks,strict=True)):
        begin=b["first"]
        ledgers["seed"].append(compare(k,begin,short,a,dict(bench=a["views"][0]["values"]["bench"],
            outline=b["start"])))
        oldrows=a["tracks"]["bench_velocity_retry"]["rows"]
        alive={n:True for n in MODES}
        for i,(item,prior) in enumerate(zip(b["rows"],oldrows,strict=True),begin+1):
            require(item["source"]==prior["source"]==a["rows"][i] and set(item["values"])==set(MODES),
                    "wrong frame")
            values=dict(legacy=prior)
            for method,v in item["values"].items():
                if v.get("box"):
                    require(b["start"].get("box") and v["source_frame"]==a["rows"][begin] and
                         v["solid"]["kind"] in ("point","wall","patches") and v["depth_proof"]["cells"]>=4,
                         "invalid proof")
                # A mode that would have terminated cannot take values
                # from a sequence kept alive by a different mode.
                raw=item["values"]["raw"]
                if not alive[method]:
                    values[method]=dict(reason="lost")
                elif v.get("box") or method=="raw":
                    values[method]=v
                elif raw.get("box"):
                    values[method]=dict(raw,ms=v["ms"]+raw["ms"]-raw["initial_ms"],retry_reason=v["reason"])
                else:
                    values[method]=v
                if not values[method].get("box"):alive[method]=False
            ledger="hold" if not short and 32<=i<=39 else "move"
            ledgers[ledger].append(compare(k,i,short,a,values))
    reports={k:table(v,k) for k,v in ledgers.items() if v}
    result=dict(reports=reports,rows=ledgers,physical=False,development=True,
                sources=[r for r,_ in blocks],code=sha(Path(__file__)))
    print("SCORED",store(root/("sequence_score_"+label+".json"),result,True))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("name")
    p.add_argument("label")
    evaluate(**vars(p.parse_args()))
