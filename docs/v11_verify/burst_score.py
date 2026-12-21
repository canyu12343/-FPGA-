"""Join analytical labels only after all predictions are sealed. Count every rejection."""
from burst_predict import (stamp,require,groups,output,sha,get,store,np,folder,Path,CASES,OPTIONS,argparse,
                           restore,burst,context)
from burst_stream import recipe
from range_stream import generated,fixture
from motion_score import evaluate,percentile
from range_score import TARGET,masks
from collections import Counter


def summarize(rows):
    return dict(total=len(rows),available=sum(r["returned"] for r in rows),
                joint=sum(r["pass_all"] for r in rows),joint_volume=sum(r["pass_volume"] for r in rows),
                elapsed_ms=percentile(rows,"elapsed"),center_mm=percentile(rows,"center_mm"),
                worst_side_pct=percentile([dict(worst=max(map(abs,r["size_pct"]))) for r in rows
                                           if "size_pct" in r],"worst"),
                reason=Counter(r["reason"] for r in rows))


def evaluate_all(series,label):
    require(series.startswith("Burst") and label.isalnum(),"series")
    root=folder(series)
    seal=stamp()
    paths=[output(root,label,i) for i in range(CASES)]
    history=[get(p) for p in paths]
    for i,h in enumerate(history):
        require(h["synthetic"] and h["signature"]==seal and
                h["inputs"]==[sha(g/"summary.json") for g in groups(root,i)],"missing or changed prediction")
    _,_,geom,_,_,proof=context(get(groups(root,0)[0]/"summary.json")["inputs"]["key"])
    rows=[]
    checks=[]
    quality=[]
    for i,h in enumerate(history):
        for mode,(g,rec) in enumerate(zip(groups(root,i),h["audit"],strict=True)):
            p=g/"summary.json"
            a=get(p)
            require(a["inputs"]==proof and a["k"]==3*i+mode and rec["source"]==sha(p) and
                     all(r["hash"]==key==sha(g/r["pixels"]) for r,key in zip(a["frames"],rec["hashes"],strict=True)),
                     "source mix")
            tag,typ,args=list(recipe(a["k"]))[8]
            require(typ==mode,"observation mismatch")
            z=args[3]
            for n,audit in enumerate(rec["checks"]):
                checks.append(dict(entry=i,view=mode,index=n,z=z,gate=audit))
            if mode==0:continue
            with generated(tag,args) as name:scene=fixture.parameters(None,name)
            frames=[restore(g,r,geom) for r in a["frames"][1:9]]
            images=np.array([(f["left"],f["right"]) for f in frames])
            record=dict(entry=i,view=mode,z=z)
            for key,source in h["alternatives"].items():
                shot=source["shots"][mode-1]
                require(shot["last"]["crc"]==frames[-1]["crc32"] and shot["last"]["id"]==frames[-1]["frame_id"],
                        "frame mismatch")
                if key in ("last","depth"):
                    data=burst.observed(frames,images,light=False,depth=key=="depth")
                    truth=masks(h["cam"],scene,dict(disp_q=data[2],conf=data[3]))
                    quality.append(dict(entry=i,view=mode,z=z,key=key,inner=truth["inner"],edge=truth["edge"]))
                for name in ("rigid","fixed"):
                    record[key+"_"+name]=evaluate(shot[name],scene,h["cam"],1)
                if mode==2:
                    joint=evaluate(source["pair"],scene,h["cam"],1)
                    if joint["returned"]:
                        # First pose has the same position and different yaw.
                        # Require the reported centre range to pass for BOTH.
                        first=evaluate(dict(box=source["pair"]["previous"]),scene,h["cam"],1)
                        joint.update(first_range_pct=first["range_pct"],
                             pass_all=joint["pass_all"] and first["pass_all"],
                             pass_volume=joint["pass_volume"] and first["pass_volume"])
                    record[key+"_pair"]=joint
            rows.append(record)
    out={}
    for k in OPTIONS:
        for route in ("rigid","fixed","pair"):
            key=k+"_"+route
            out[key]=dict(all=summarize([r[key] for r in rows if key in r]),
                     **{str(z):summarize([r[key] for r in rows if r["z"]==z and key in r]) for z in TARGET})
            v=out[key]["all"]
            print(key,v["available"],v["joint"],v["joint_volume"],"/",v["total"],v["worst_side_pct"],v["reason"])
    veto={}
    for mode in ("global","tiles","local"):
        veto[mode]=[]
        for j in range(3):
            tests=[r["gate"][mode] for r in checks if r["index"]==j]
            veto[mode].append(dict(ms=percentile(tests,"ms"),cases=Counter(t["verdict"] for t in tests)))
        print(mode,[x["cases"] for x in veto[mode]])
    print("SEALED",store(root/("burst_score_"+label+".json"),
            dict(code=sha(Path(__file__)),history=[sha(p) for p in paths],summary=out,rows=rows,
                 checks=checks,gates=veto,quality=quality,synthetic=True),True))


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("series")
    cli.add_argument("label")
    a=cli.parse_args()
    evaluate_all(a.series,a.label)
