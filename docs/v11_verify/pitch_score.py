"""Join the renderer after predicting all 60 frames. Retain refusals."""
from pitch_predict import versions,require,sha,store,get,Path,folder,argparse,np,METHODS
from pitch_stream import recipe,BANDS,fixture
from range_stream import generated
from collections import Counter


def compare(dims,target):
    if dims is None:return {}
    true=np.asarray(target)
    true[:2]=np.sort(true[:2])[::-1]
    e=100*(np.asarray(dims)/true-1.)
    return dict(signed=e.tolist(),maximum=float(max(abs(e))),volume=float(100.*(np.prod(dims)/np.prod(true)-1.)))


def combine(entries):
    result={}
    for name in (*METHODS,"outline","verified"):
        both=[v[name] for v in entries if name in v and v[name]]
        er=[w["maximum"] for w in both]
        result[name]=dict(accepted=len(er),within_three=int(sum(x<3. for x in er)),
                          median=float(np.median(er)) if er else None,over_ten=int(sum(x>10. for x in er)))
    result["screen"]=Counter(v["status"] for v in entries)
    result["veto"]=Counter(k for v in entries for k in v["issues"])
    return result


def run(series,tag):
    require(series.startswith("Pitch") and tag.isalnum(),"pitch tag")
    root=folder(series)
    paths=[root/("group_%02d"%i)/("methods_"+tag+".json") for i in range(len(BANDS))]
    ver=versions()
    history=[get(path) for path in paths]
    require(all(a["code"]==ver and a["synthetic"] and a["source"]==sha(path.parent/"summary.json")
                for a,path in zip(history,paths,strict=True)),"missing predictions")
    rows=[]
    for i,(path,a) in enumerate(zip(paths,history,strict=True)):
        group=get(path.parent/"summary.json")
        for j,((tag0,_,dims),v,z) in enumerate(zip(recipe(i),a["records"],group["frames"],strict=True)):
            require(v["h"]==z["hash"]==sha(path.parent/z["pixels"]),"hash mismatch")
            with generated(tag0,dims) as t:_,d,*_=fixture.parameters(None,t)
            d=d.astype(float)
            row=dict(band=BANDS[i],index=j,status=v["cap"]["status"],issues=[])
            for name,r in v["single"].items():
                row[name]=compare((r.get("box") or r).get("dims"),d)
            for s in v["cap"]["tests"]:
                # All test objects have height along the local vertical.
                # A rejected outline is diagnostic. Never count it as a result.
                cap=v["cap"]
                g=s["outline"]
                row["issues"].extend(s.get("issues",[s.get("error","unknown")]))
                row["outline"]=compare(sorted([cap["surface_mm"][0],g["thickness_mm"]],reverse=True)
                                        +[cap["surface_mm"][1]-g["front_shorten_mm"]],d)
                row["verified"]=compare(s.get("diagnostic_cuboid",{}).get("dims"),d)
            rows.append(row)
    require(len(rows)==60,"fixture count")
    out=dict(rows=rows,all=combine(rows),bands={str(b):combine([r for r in rows if r["band"]==b]) for b in BANDS},
             stamps=[sha(p) for p in paths],script=sha(Path(__file__)),synthetic_only=True)
    print(store(root/("pitch_score_"+tag+".json"),out,True))
    print(out["all"])
    for k,v in out["bands"].items():
        print(k,v["screen"],"count <3%",{j:s["within_three"] for j,s in v.items() if "within_three" in s})

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("series")
    p.add_argument("label")
    a=p.parse_args()
    run(a.series,a.label)
