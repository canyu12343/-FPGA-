"""Join development dimensions only after every trajectory has been predicted."""
from handling_score import get,store,sha,require,Path,np,folder,argparse,source,inputs,compare,table
from motion_light_predict import pins,MODES


def evaluate(series,label):
    root=folder(series)
    require(label.isalnum(),"label")
    _,_,short=source(root)
    data=inputs(root,"A",short)
    code=pins()
    tracks=[]
    for k,(p,base) in enumerate(data):
        path=root/("group_%02d"%k)/("motion_light_"+label+".json")
        q=get(path)
        require(q["source"]==p and q["pins"]==code and not q["physical"] and q["development"],
                "unsealed data")
        tracks.append((sha(path),q["rows"]))
    rows=[]
    holds=[]
    for k,((_,a),(_,source_rows)) in enumerate(zip(data,tracks,strict=True)):
        st=a["started"]
        raw=a["tracks"]["bench_velocity_retry"]["rows"]
        require(len(raw)==len(a["rows"])-1-st,"bad track")
        for j,(r,q) in enumerate(zip(raw,source_rows,strict=True),st+1):
            require(a["rows"][j]==q["source"]==r["source"] and
                    set(q["values"])==set(MODES),"exposure")
            values=dict(start=r)
            for name,v in q["values"].items():
                require(v["frame"]==r["source"] and (r.get("box") or not v.get("box")),"stale frame")
                dt=(r["ms"]+v["ms"]) if "ms" in r else None
                values[name]=dict(v,ms=dt)
                values[name+"_defer"]=dict(v if v.get("box") else r,ms=dt)
            record=compare(k,j,short,a,values)
            if 32<=j<=39:holds.append(record)
            else:rows.append(record)
    report=dict(move=table(rows,"move"))
    if holds:report["hold"]=table(holds,"hold")
    for phase,subset in (("move",rows),("hold",holds)):
        if not subset:continue
        for key,stat in report[phase].items():
            v=[r[key]["volume"] for r in subset if r["positive"] and r[key].get("returned")]
            stat.update(bias=float(np.median(v)) if v else None)
    out=root/("motion_light_score_"+label+".json")
    print("SCORED",store(out,dict(code=sha(Path(__file__)),synthetic=True,physical=False,
         reports=report,motion=rows,final=holds,origin=[p for p,_ in tracks]),True))


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("series")
    parser.add_argument("label")
    evaluate(**vars(parser.parse_args()))
