"""Independent scorer for motion after sealing all inference records."""
from motion_predict import (np,Path,get,store,folder,sha,stamp,require,argparse,Counter)
from motion_stream import recipe
from range_stream import generated,fixture
from range_score import TARGET


def evaluate(v,scene,cam,k):
    b=v.get("box")
    out=dict(returned=bool(b),pass_all=False,pass_volume=False,reason=v.get("reason") or "ok",
             elapsed=v.get("ms"),inherited=v.get("inherited_dimensions",False))
    if not b or k in (8,9):return out
    C,D,M,*_=scene
    dims=np.r_[np.sort(D[:2])[::-1],D[2]]
    xyz=np.array(b["xyz"])
    B=np.array([cam["baseline_mm"]*.5,0.,0.])
    delta=np.array(b["dims"])/dims-1.
    d=b["rig_range_mm"]/np.linalg.norm(C-B)-1.
    limit=TARGET[C[2]]*.01
    valid=max(np.max(abs(delta)),abs(d))<limit
    volume=abs(np.prod(delta+1.)-1.)
    return dict(out,pass_all=bool(valid),pass_volume=bool(valid and volume<limit),
                size_pct=(delta*100.).tolist(),range_pct=float(d*100.),center_mm=float(np.linalg.norm(xyz-C)),
                volume_pct=float(volume*100.))


def percentile(rows,key):
    v=[r[key] for r in rows if r.get(key) is not None]
    if not v:return None
    return np.percentile(v,[50,95,100]).round(4).tolist()


def summary(rows,name):
    tracked=name not in ("rigid","fixed")
    seed=[r[name] for r in rows if r["i"]==1]
    test=[r[name] for r in rows if 2<=r["i"]<=7]
    return dict(seed=sum(r["returned"] for r in seed),capacity=len(test),
         output=sum(r["returned"] for r in test),joint=sum(r["pass_all"] for r in test),
         joint_volume=sum(r["pass_volume"] for r in test),center_mm=percentile(test,"center_mm"),
         elapsed_ms=percentile(test,"elapsed"),inherited=sum(r["inherited"] for r in test),
         switched_output=sum(r[name]["returned"] for r in rows if r["i"]==8),
         empty_output=sum(r[name]["returned"] for r in rows if r["i"]==9),
         switch_attempts=sum(r[name]["reason"]!="lost" for r in rows if r["i"]==8),
         on_wrong_item="should stop" if tracked else "new acquisition permitted",
         cases=Counter(r["reason"] for r in test))


def score(series,label):
    require(series.startswith("Move") and label.isalnum(),"run")
    root=folder(series)
    files=[root/("group_%02d"%i)/("track_"+label+".json") for i in range(8)]
    history=[get(p) for p in files]
    code=stamp()
    rows=[]
    for j,(p,h) in enumerate(zip(files,history,strict=True)):
        path=p.parent/"summary.json"
        a=get(path)
        require(h["versions"]==code and h["synthetic"] and h["source"]==sha(path),"drift")
        for i,(r,record,(tag,mode,args)) in enumerate(zip(h["records"],a["frames"][1:],list(recipe(j))[1:],strict=True),1):
            require(record["hash"]==r["source"]==sha(p.parent/record["pixels"]) and
                   r["identity"]["id"]==record["seq"],"swapped exposure")
            with generated(tag,args) as name:scene=fixture.parameters(None,name)
            methods=r["estimates"].keys()
            out={name:evaluate(v,scene,h["cam"],i) for name,v in r["estimates"].items()}
            rows.append(dict(group=j,i=i,z=args[3],**out))
    require(len(rows)==72,"failed sequence")
    summary0={k:summary(rows,k) for k in methods}
    bands={str(z):{k:summary([r for r in rows if r["z"]==z],k) for k in methods} for z in TARGET}
    for k,v in summary0.items():print(k,v)
    print(store(root/("motion_score_"+label+".json"),
        dict(files=[sha(p) for p in files],results=rows,all=summary0,bands=bands,
             synthetic=True,script=sha(Path(__file__))),True))

if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("series")
    cli.add_argument("label")
    a=cli.parse_args()
    score(a.series,a.label)
