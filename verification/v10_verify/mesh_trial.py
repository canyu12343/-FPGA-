"""Read-only replay of selected raw vertices, with truth isolated in the score step."""
from position_trial import cache,sources
from train_io import (catalog,require,image,ROOT,INPUT_SHA,sha,store,get,stamp,SIM,np,Path)
from sampled_mesh_v10 import reconstruct,mesh,encode,fallback,verify_measurements
from raw_surface_v9 import NMIN
from hashlib import sha256
import sys
HERE=Path(__file__).resolve()
POSE=SIM/"position_c.json"

def pins():
    return {**sources(),"mesh_trial":sha(HERE),"position":sha(POSE),
            **{n:sha(ROOT/("software/host_pc/"+n+".py")) for n in ("sampled_mesh_v10","contest_mesh_v9","raw_surface_v9")}}

def create(folder):
    start=pins()
    all_frames=get(POSE)
    require(all_frames["sources"]==sources() and all_frames["sha"]==INPUT_SHA,"unbound selections")
    inputs,_=catalog()
    items={}
    for k,rec in cache():
        f=inputs[k]
        a=all_frames["data"][k]
        require(f["raw"]==a["raw"],"wrong input")
        samples=image(f["raw"])
        cam=f["cal"]
        old=fallback(samples,f["loc"],cam)
        verify_measurements(old,samples[0],*samples[2:],cam)
        v,w,layers=reconstruct(samples,cam,a["guard"],dict(options=rec,location=f["loc"]))
        if w is None:require(np.array_equal(v,old),"fallback modified")
        ids=mesh(v,samples[0].shape,cam)
        path=folder/(k+".npz")
        with path.open("xb") as out:
            np.savez(out,old=old,points=v,ids=ids,weights=np.empty(0) if w is None else w,**layers)
        items[k]=dict(source=a["guard"]["source"],file=sha(path),raw=f["raw"],
                      ply=sha256(encode(v,ids)).hexdigest(),triangles=len(ids),vertices=len(v))
        if len(items)%100==0:print("saved",len(items),flush=True)
    require(start==pins() and items.keys()==inputs.keys(),"incomplete mesh bank")
    print(store(folder/"index.json",dict(train_only=True,physical=False,sources=start,files=items)))

def faces(v,ids,obj,w):
    if not len(ids):return dict(triangles=0,off_object=0,poor_code=0)
    x,y,d,_,_=obj[1]
    ordered=x.astype(int)+w*y.astype(int)
    pix=v["u"].astype(int)+w*v["v"].astype(int)
    n=np.searchsorted(ordered,pix).clip(0,len(ordered)-1)
    hit=ordered[n]==pix
    good=hit&(abs(v["q"]/64.-d[n])<=.25)
    return dict(triangles=len(ids),off_object=int((~hit[ids].all(axis=1)).sum()),
                poor_code=int((~good[ids].all(axis=1)).sum()))

def stats(rows,method):
    pos=[r for r in rows if r["positive"]]
    ok=[r[method] for r in pos if r[method]["n"]>=NMIN]
    count=sum(r["n"] for r in ok)
    def quantile(name):
        a=[r[name] for r in ok if r.get(name) is not None]
        return np.round(np.percentile(a,[10,50,90]),6).tolist() if a else None
    pct={k:quantile(k) for k in ("n","purity","coverage","p50_mm","p90_mm","d_med_px")}
    return dict(usable=len(ok),positive=len(pos),flat=len(rows)-len(pos),
                false_flat=sum(1 for r in rows if not r["positive"] and r[method]["n"]>=NMIN),
                points=count,pure99=sum(r["purity"]>=.99 for r in ok),
                total_purity=sum(r["hit"] for r in ok)/max(1,count),
                inlier025=sum(r.get("inlier025",0) for r in ok)/max(1,count),
                mean_all_coverage=sum(r["coverage"] for r in ok)/max(1,len(pos)),p10_50_90=pct)

def group(rows):
    out={n:stats(rows,n) for n in ("old","all","inner","raised")}
    out["faces"]={n:sum(r["faces"][n] for r in rows) for n in ("triangles","off_object","poor_code")}
    out["meshed"]=sum(r["faces"]["triangles"]>0 for r in rows)
    return out

def evaluate(folder):
    from score import refs
    from sample_support import accuracy
    catalog()
    p=folder/"index.json"
    a=get(p)
    require(a["sources"]==pins(),"changed prediction bank")
    rows=[]
    for k,z,key,obj in refs():
        f=folder/(k+".npz")
        require(sha(f)==a["files"][k]["file"],"changed vertices")
        with np.load(f,allow_pickle=False) as m:
            v=m["points"]
            ids=m["ids"]
            require(sha256(encode(v,ids)).hexdigest()==a["files"][k]["ply"],"ply mismatch")
            require(obj or len(ids)==0,"meshed flat")
            cols=dict(old=m["old"],all=v,inner=v[m["inliers"]] if "inliers" in m else v,
                      raised=v[m["raised"]] if "raised" in m else v)
            r=dict(i=k,key=key,source=a["files"][k]["source"],positive=bool(obj),range_mm=z,faces=faces(v,ids,obj,640))
            for name,pts in cols.items():r[name]=accuracy(pts,obj,640) if obj else dict(n=len(pts))
            rows.append(r)
    require(len(rows)==572 and a["sources"]==pins(),"partial score")
    groups={"total":rows,"paired":[r for r in rows if min(r["old"]["n"],r["all"]["n"])>=NMIN],
            "resampled":[r for r in rows if r["source"] in ("observed","outline")]}
    for z in (500,1000,2000,3000):groups[str(z)]=[r for r in rows if r["range_mm"]==z]
    for g in ("legacy","nominal","offset","transfer","wire"):groups[g]=[r for r in rows if r["key"][0]==g]
    sums={n:group(t) for n,t in groups.items()}
    print("full",sums["total"],flush=True)
    print(store(folder/"scores.json",dict(index=sha(p),train_only=True,physical=False,summary=sums,rows=rows,
        metric=sha(ROOT/"verification/v9_verify/sample_support.py")),True))

if __name__=="__main__":
    if len(sys.argv)==1:
        folder=SIM/("mesh_"+stamp())
        folder.mkdir()
        print(folder,flush=True)
        create(folder)
    else:
        folder=(SIM/sys.argv[1]).resolve()
        require(folder.parent==SIM.resolve() and folder.name.startswith("mesh_"),"wrong input")
    evaluate(folder)
