"""Compare a current measurement with a same-object history on identical frames.

The fixed-schedule poses and their dimensions occur only on this side of the
sealed prediction boundary. All positives, missed frames and controls count.
"""
from handling_score import (inputs,compare,table,metrics,source,folder,argparse,require,
                             np,Path,store,get,sha)
from sweep_predict import pins,sweep


def gather(root,tag,short):
    out=[]
    versions=pins()
    for k,(prev,a) in enumerate(inputs(root,"A",short)):
        path=root/("group_%02d"%k)/("sweep_"+tag+".json")
        b=get(path)
        require(b["source"]==prev and b["pins"]==versions and b["development"] and
                not b["physical"] and set(b["tracks"])==set(a["views"][0]["values"]),"unsealed")
        for name,record in b["tracks"].items():
            require(len(record)==len(a["rows"])-a["started"]-1,"missing sample")
        out.append((prev,sha(path),a,b))
    return out


def paired(rows,orig,key):
    yes=[r for r in rows if r["positive"] and r[key].get("pooled")]
    require(all(r[key].get("returned") and r[orig].get("returned") for r in yes),"unmatched")
    delta=[r[key]["max_pct"]-r[orig]["max_pct"] for r in yes]
    counts={k:metrics([(True,r[k]) for r in yes]) for k in (orig,key)}
    return dict(n=len(yes),count=counts,improved=sum(v<0. for v in delta),
                med_pp=float(np.median(delta)) if delta else None,
                improved_hits=sum(bool(r[key].get("joint")) and not r[orig].get("joint") for r in yes),
                lost_hits=sum(bool(r[orig].get("joint")) and not r[key].get("joint") for r in yes))


def score(series,label):
    root=folder(series)
    require(label.isalnum(),"label")
    _,_,short=source(root)
    data=gather(root,label,short)
    moving=[]
    stopped=[]
    for k,(_,_,a,b) in enumerate(data):
        first=a["started"]
        for i in range(first+1,len(a["rows"])):
            values={}
            info={}
            for name,track in b["tracks"].items():
                old=a["tracks"][name+"_velocity_retry"]["rows"][i-first-1]
                ident=a["rows"][i]
                batch=track[i-first-1]
                require(ident==batch["source"]==old["source"] and
                        set(batch["values"])==set(sweep.METHODS),"crossed frame")
                values[name+"_current"]=old
                for method,y in batch["values"].items():
                    key=name+"_"+method
                    ok=bool(y.get("box"))
                    if ok:
                        n=y["samples"]
                        require(2<=n<=min(24,i-first) and y["since"]==a["rows"][i-n+1] and
                            y["pooled"] and not y["independent"] and y["source_frame"]==a["rows"][first] and
                            y["frame"]==ident==old["frame"] and y["method"]==method and old.get("box") and
                            y["depth_proof"]["cells"]>=4,"invalid combination")
                    # Revert only to an optical fit of this identical exposure when pooling
                    # was impossible. A refusal stays a refusal and no old estimate is used.
                    elapsed=old.get("ms")
                    values[key]=dict(y if ok else old,ms=elapsed+y["ms"] if elapsed is not None else None)
                    info[key]=dict(pooled=ok,why=y.get("reason"),samples=y.get("samples"),
                                   degrees=y.get("yaw_span_deg"),extra_ms=y["ms"])
            row=compare(k,i,short,a,values)
            for key,v in info.items():row[key].update(v)
            (stopped if not short and 32<=i<=39 else moving).append(row)
    report={}
    for title,rows in (("motion",moving),("after_motion",stopped)):
        if not rows:continue
        report[title]=table(rows,title)
        for name in data[0][3]["tracks"]:
            for method in sweep.METHODS:
                key=name+"_"+method
                v=paired(rows,name+"_current",key)
                report[title][key]["matched"]=v
                print(title+"/matched",key,v["n"],v["improved"],v["improved_hits"],v["lost_hits"],
                      None if not v["n"] else round(v["med_pp"],4))
    proof=store(root/("sweep_score_"+label+".json"),dict(physical=False,synthetic=True,
        report=report,motion=moving,final=stopped,inputs=[r[:2] for r in data],
        scoring=[sha(Path(__file__)),sha(Path(__file__).with_name("handling_score.py")),
                 sha(Path(__file__).with_name("range_score.py"))]),True)
    print("SCORED",proof)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("series")
    p.add_argument("label")
    score(**vars(p.parse_args()))
