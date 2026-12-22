"""Post-seal only. Evaluate both stationary estimates and entire trajectories.

Lost initialization, refusals and missed frames remain in the denominators.
Report carried-over successes on a new parcel separately as a false positive.
"""
from collections import Counter
from handling_predict import get,store,sha,require,Path,np,folder,checksums,argparse,source,m
from range_score import TARGET,inspect
from range_stream import generated,fixture
from handling_stream import scenario,pose,TOTAL,POS
from motion_stream import recipe


def inputs(root,tag,short):
    expected=checksums()
    data=[]
    for k in range(8 if short else TOTAL):
        g=root/("group_%02d"%k)
        src=g/"summary.json"
        out=g/("handling_"+tag+".json")
        a=get(out)
        ok=get(src)
        require(a["sources"]==expected and sha(src)==a["input"] and
            a["development"] and not a["physical"] and len(a["rows"])==(10 if short else 42)
            and ok["k"]==k and a["hashes"]==[r["hash"] for r in ok["frames"]],"unsealed prediction")
        require(a["cam"]==ok["inputs"]["camera"],"profile mismatch")
        for ident,r in zip(a["rows"],ok["frames"],strict=True):
            require(ident["id"]==r["seq"] and ident["tick"]==str(r["tick"]) and
                    ident["crc"]==r["crc"],"mixed identities")
        data.append((sha(out),a))
    return data


def target(k,j,short,cam):
    if short:
        if not 1<=j<=7:return None
        tag,_,args=list(recipe(k))[j]
        with generated(tag,args) as key:truth=fixture.parameters(None,key)
    else:
        row=scenario(k,j)
        if k>=POS or row.mode!="box":return None
        truth=pose(row)
    C,size,_,_,_,empty=truth
    z=int(C[2])
    require(not empty and z in TARGET,"validation setup")
    distance=np.linalg.norm(C-[cam["baseline_mm"]/2,0.,0.])
    truth=dict(size=size,center=C,center_range=distance)
    return truth,z


def compare(k,i,short,item,values):
    truth=target(k,i,short,item["cam"])
    result=dict(group=k,index=i,z=truth[1] if truth else 0,positive=bool(truth))
    for name,v in values.items():
        require(not v.get("inherited_dimensions") and not v.get("accuracy_verified"),"inherited side")
        if v.get("frame"):require(v["frame"]==item["rows"][i],"wrong exposure")
        val=inspect(v,*truth) if truth else dict(returned=bool(v.get("box")),
            reason=v.get("reason") or None,ms=v.get("ms"))
        val.update(retry=bool(v.get("retry_reason")),route=v.get("route"))
        result[name]=val
    return result


def metrics(seq):
    yes=[v for valid,v in seq if valid]
    errors=[v["max_pct"] for v in yes if v.get("returned")]
    elapsed=[v["ms"] for v in yes if v.get("ms") is not None]
    def pp(values):
        return np.percentile(values,(50,90,95,100)).round(5).tolist() if values else None
    return dict(n=len(yes),negative=len(seq)-len(yes),outputs=len(errors),
              hits=sum(bool(v.get("joint")) for v in yes),
              volume=sum(v.get("joint",False) and v["volume_ok"] for v in yes),
              over10=sum(e>10. for e in errors),
              false=sum(bool(v.get("returned")) for valid,v in seq if not valid),
              err_percent=pp(errors),ms=pp(elapsed),attempts=len(elapsed),
              additional=sum(v.get("retry",False) for v in yes),
              reasons=dict(Counter(v.get("reason") for v in yes if v.get("reason"))))


def table(rows,legend):
    names=sorted(set(rows[0])-{"group","index","z","positive"})
    result={}
    for name in names:
        cases=[(r["positive"],r[name]) for r in rows]
        val=metrics(cases)
        bands={str(z):metrics([c for c,r in zip(cases,rows) if r["z"]==z]) for z in TARGET}
        val["bands"]=bands
        result[name]=val
        time=val["ms"]
        print(legend,name,*(val[k] for k in ("n","negative","outputs","hits","volume","over10","false",
                  "attempts","additional")),[r["hits"] for r in bands.values()],time[:3] if time else "-")
    return result


def evaluate(series,label):
    root=folder(series)
    require(label.isalnum(),"label")
    _,_,short=source(root)
    data=inputs(root,label,short)
    views=[]
    moving=[]
    joint=[]
    shifted=[]
    for k,(_,a) in enumerate(data):
        start=a["started"]
        n=len(a["rows"])
        require(start==(1 if short else 15),"start")
        for i,v in zip(([start] if short else [start,39]),a["views"],strict=True):
            require(v["source"]==a["rows"][i],"shot")
            views.append(compare(k,i,short,a,v["values"]))
        if not short:
            x=a["joint"]
            require(bool(x.get("box"))==bool(x.get("previous")),"unpaired")
            left=compare(k,15,short,a,dict(a=dict(box=x.get("previous"))))["a"]
            value=compare(k,39,short,a,dict(joint=x))
            both=value["joint"]
            if x.get("box") and value["positive"]:
                both.update(max_pct=max(both["max_pct"],left["max_pct"]),
                            joint=bool(both["joint"] and left["joint"]),
                            volume_ok=bool(both["volume_ok"] and left["volume_ok"]))
            joint.append(value)
        for j in range(start+1,n):
            values={}
            for name,row in a["tracks"].items():
                y=row["rows"][j-start-1]
                require(y["source"]==a["rows"][j] and len(row["rows"])==n-start-1,"motion")
                if y.get("box"):require(y["source_frame"]==a["rows"][start],"seed")
                values[name]=y
            row=compare(k,j,short,a,values)
            if not short and 32<=j<=39:shifted.append(row)
            else:moving.append(row)
    out=dict(still=table(views,"static"),motion=table(moving,"move"))
    if joint:
        out.update(paired=table(joint,"pair"),after_motion=table(shifted,"hold"))
    path=root/("handling_score_"+label+".json")
    print("SCORED",store(path,dict(report=out,studies=[p for p,_ in data],code=sha(Path(__file__)),
        synthetic=True,physical=False,views=views,paired=joint,motion=moving,final=shifted),True))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("series")
    p.add_argument("label")
    evaluate(**vars(p.parse_args()))
