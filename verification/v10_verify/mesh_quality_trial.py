"""Select display masks before opening the visible reference. All alternatives retain Q6."""
from mesh_trial import (Path,sha,SIM,store,pins,ROOT,cache,image,get,catalog,require,mesh,POSE,faces,stats,np)
from mesh_quality_v10 import layers
import sys
def ids():
    return {**pins(),"quality":sha(ROOT/"software/host_pc/mesh_quality_v10.py"),"quality_trial":sha(Path(__file__))}
def predict(folder):
    frozen=ids()
    inputs,_=catalog()
    poses=get(POSE)["data"]
    batch=get(folder/"index.json")
    require(batch["sources"]==pins(),"changed raw data")
    out=folder/"policy"
    out.mkdir(exist_ok=True)
    hashes={}
    for k,rec in cache():
        p=folder/(k+".npz")
        require(sha(p)==batch["files"][k]["file"],"wrong samples")
        with np.load(p,allow_pickle=False) as m:
            v=m["points"]
        pose=poses[k]["guard"]
        masks=layers(v,pose,dict(options=rec))
        name=out/(k+".npz")
        if name.exists():
            with np.load(name,allow_pickle=False) as f:require(all(np.array_equal(f[n],r) for n,r in masks.items()),"changed mask")
        else:
            with name.open("xb") as f:np.savez(f,**masks)
        hashes[k]=sha(name)
    require(ids()==frozen and hashes.keys()==inputs.keys(),"missing subset")
    print(store(out/"index.json",dict(train_only=True,physical=False,masks=hashes,sources=frozen,raw=sha(folder/"index.json")),True))
def evaluate(folder):
    from sample_support import accuracy
    from score import refs
    inputs,_=catalog()
    folder=folder.resolve()
    a=get(folder/"policy/index.json")
    data=get(folder/"index.json")
    require(a["raw"]==sha(folder/"index.json") and a["sources"]==ids(),"mixed runs")
    rows=[]
    for k,z,key,obj in refs():
        p=folder/(k+".npz")
        t=folder/"policy"/(k+".npz")
        require(sha(p)==data["files"][k]["file"] and sha(t)==a["masks"][k],"changed frame")
        row=dict(i=k,key=key,range_mm=z,positive=bool(obj),source=data["files"][k]["source"])
        with np.load(p,allow_pickle=False) as m, np.load(t,allow_pickle=False) as policy:
            v=m["points"]
            methods=list(policy.keys())
            for n in methods:
                u=v[policy[n]]
                hh=mesh(u,(480,640),inputs[k]["cal"]) if len(u)>=32 else np.empty((0,3),int)
                row[n]=dict(accuracy(u,obj,640) if obj else dict(n=len(u)),**faces(u,hh,obj,640))
        rows.append(row)
        if len(rows)%100==0:print("scores",len(rows),flush=True)
    summary={}
    for group in ("total","resampled","wire",500,1000,2000,3000):
        sub=[r for r in rows if (group=="total" or r["range_mm"]==group or group==r["key"][0] or
             (group=="resampled" and r["source"] in ("observed","outline")))]
        result={}
        for n in methods:
            counts={k:sum(r[n][k] for r in sub) for k in ("off_object","poor_code","triangles")}
            val=dict(stats(sub,n),meshed=sum(r[n]["triangles"]>0 for r in sub),**counts)
            result[n]=val
            if group in ("total","resampled"):print(group,n,val["usable"],val["points"],val["meshed"],
                 *[round(val[k],4) for k in ("total_purity","inlier025","mean_all_coverage")],counts,flush=True)
        summary[str(group)]=result
    require(len(rows)==572 and ids()==a["sources"],"unsealed")
    print(store(folder/"policy/scores.json",dict(summary=summary,rows=rows,source=sha(folder/"policy/index.json"),
          train_only=True,physical=False),True))

if __name__=="__main__":
    folder=(SIM/sys.argv[1]).resolve()
    require(folder.parent==SIM.resolve() and folder.name.startswith("mesh_"),"wrong folder")
    predict(folder)
    evaluate(folder)
