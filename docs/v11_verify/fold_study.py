"""Separated predictions and thickness-only interpretation under controlled elevation."""
from pitch_predict import context,restore,folder,require,get,store,sha,Path,np,m,argparse
from fold_probe import fold
from collections import Counter


def pins():
    paths=[Path(__file__),Path(fold.__file__),Path(fold.ribbon.__file__),Path(fold.hull.__file__)]
    return {p.name:sha(p) for p in paths}


def run(series,tag,score):
    require(series.startswith("Pitch") and tag.isalnum(),"bad synthetic source")
    root=folder(series)
    versions=pins()
    gs=[root/("group_%02d"%k) for k in range(6)]
    files=[g/"summary.json" for g in gs]
    inputs=[sha(p) for p in files]
    cases=[get(p) for p in files]
    _,_,geom,_,_,proof=context(cases[0]["inputs"]["key"])
    require(proof["generated_in_memory"] and not proof["physically_captured"] and
            all(v["inputs"]==proof and len(v["frames"])==10 for v in cases),"expected controlled trials")
    target=root/("edges_"+tag+".json")
    cam=m.camera(geom)
    if score:
        saved=get(target)
        require(saved["code"]==versions and inputs==saved["inputs"] and saved["generated"],"unmatched predictions")
        return evaluate(target,saved["rows"],cases)
    rows=[]
    for g,case in zip(gs,cases,strict=True):
        for desc in case["frames"]:
            f=restore(g,desc,geom)
            row=dict(key=desc["hash"])
            try:
                proposal=geom.check(f)["proposal"]
                require(proposal is not None,"no_hardware")
                row.update(fold.estimate(m.planes(f),cam,proposal))
            except m.NUMERIC as e:row["reason"]=str(e)[:100]
            rows.append(row)
        print(len(rows),flush=True)
    require(versions==pins() and len(rows)==60,"drift")
    print(store(target,dict(code=versions,inputs=inputs,generated=True,rows=rows),True))


def evaluate(target,rows,cases):
    from pitch_stream import recipe,BANDS
    result=[]
    reasons=Counter()
    for i,r in enumerate(rows):
        g,j=divmod(i,10)
        desc=cases[g]["frames"][j]
        require(sha(target.parent/("group_%02d"%g)/desc["pixels"])==r["key"]==desc["hash"],"wrong input")
        _,_,dims=list(recipe(g))[j]
        z=dims[1]
        value=dict(edge_index=i,band=BANDS[g])
        if r.get("reason"):reasons[r["reason"]]+=1
        for a in r.get("angles",[]):
            if "reason" in a:
                reasons[a["reason"]]+=1
                continue
            for version in ("linked","free","profile"):
                candidates=[s[version]["thickness_mm" if version=="profile" else "t"] for s in a["eyes"]]
                value[version]=100.*(float(np.mean(candidates))/z-1.)
            for k in r["original"]:
                if k["edge"]==a["edge"]:
                    value["outline"]=100.*(k["thickness_mm"]/z-1.)
            value["angle"]=float(np.mean([v["view_angle"] for v in a["eyes"]]))
        result.append(value)
    print(reasons)
    for name in ("free","linked","profile","outline"):
        s=[abs(r[name]) for r in result if name in r]
        print(name,len(s),np.round(np.percentile(s,[50,90,100]),2) if s else None,"<3%",sum(e<3. for e in s))
    print(store(target.with_name(target.stem+"_score.json"),dict(code=pins(),source=sha(target),results=result),True))

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("series")
    p.add_argument("tag")
    p.add_argument("--score",action="store_true")
    v=p.parse_args()
    run(v.series,v.tag,v.score)
