"""Rebuild the alternatives without references, then independently score each."""
import sys,re,hashlib
from train_io import Path,SIM,ROOT,get,sha,store,require,np
from rebuild_v10 import hashes,encode
from mesh_topology_v10 import area,layout,choose,checks
from mesh_trial import stats
from sample_support import accuracy
from collections import Counter

def identity(tag):
    return dict(hashes(tag),method=sha(ROOT/"software/host_pc/mesh_topology_v10.py"),
        experiment=sha(Path(__file__)),oracle=sha(ROOT/"verification/v9_verify/sample_support.py"),
        counts=sha(Path(__file__).with_name("mesh_trial.py")))

def archive(name):
    require(re.fullmatch(r"geometry_(matrix|vga)_\d{8}_\d{6}_\d{6}",name),"not a development run")
    folder=SIM/name
    tag=name.split("_")[1]
    a=get(folder/"index.json")
    require(a["tag"]==tag and a["train_only"] and not a["physical"] and not a["errors"] and
            a["sources"]==hashes(tag),"unbound replay")
    return tag,folder,a["data"]

def raw(folder,row):
    p=folder/row["points"]
    require(p.parent==folder and sha(p)==row["points_sha"],"changed mesh source")
    with np.load(p,allow_pickle=False) as packed:
        return {k:packed[k] for k in packed}

def prepare(tag,folder,data):
    dest=folder/"topology"
    dest.mkdir(exist_ok=True)
    frozen=identity(tag)
    hashes={}
    for k,row in data.items():
        arr=raw(folder,row)
        v=arr["v"][arr["strict"]]
        require(hashlib.sha256(encode(v,arr["ids"])).hexdigest()==row["geometry"]["ply"],"different vertices")
        choice=layout(v,row["shape"],row["geometry"]["model"])
        scores=dict(original=arr["ids"],grid=choose(choice,-1.,True),adjacent=choose(choice,-1.),
                    moderate=choose(choice,.5),strict=choose(choice,2.**-.5))
        path=dest/row["points"]
        for idx in scores.values():checks(v,idx,row["shape"])
        if path.exists():
            with np.load(path,allow_pickle=False) as prior:
                require(all(np.array_equal(prior[n],t) for n,t in scores.items()),"changed topology")
        else:
            with path.open("xb") as f:np.savez(f,**scores)
        hashes[k]=sha(path)
    require(frozen==identity(tag),"stale production run")
    print(store(dest/"index.json",dict(index=sha(folder/"index.json"),files=hashes,sources=frozen),True))

def quality(v,ids,ref):
    if not len(ids):
        return dict(triangles=0,vertices=0,off_object=0,poor_code=0,crease=0,normal45=0,normal60=0,
                    clean=0,surface=0,clean_vertices=0)
    valid,good,side,normals=ref
    ok=valid[ids].all(axis=1)
    close=good[ids].all(axis=1)
    same=ok&(np.ptp(side[ids],axis=1)==0)
    n,l=area(v,ids)
    dot=np.einsum("ij,ij->i",n,normals[ids[:,0]])/l
    match45=dot>=2.**-.5
    match60=dot>=.5
    clean=same&match45&close
    return dict(triangles=len(ids),vertices=len(np.unique(ids)),off_object=int((~ok).sum()),
          poor_code=int((~close).sum()),crease=int((ok&~same).sum()),normal45=int((same&~match45).sum()),
          normal60=int((same&~match60).sum()),clean=int(clean.sum()),surface=int(same.sum()),
          clean_vertices=len(np.unique(ids[clean])))

def match(v,m,visible,width):
    from transfer_train import pose
    axes,c,half,_=pose(m)
    x,y,d,_,_=visible
    ids=(y*width+x).astype("i8")
    observed=v["u"].astype("i8")+v["v"].astype("i8")*width
    n=np.searchsorted(ids,observed).clip(0,len(ids)-1)
    hit=ids[n]==observed
    good=hit&(abs(v["q"]/64.-d[n])<=.25)
    cam=m["cam"]
    z=cam["fx"]*cam["baseline_mm"]/(d[n]-cam["d_cx"])
    ideal=np.column_stack(((x[n]-cam["cx"])*z/cam["fx"],(y[n]-cam["cy"])*z/cam["fy"],z))
    local=(ideal-c)@axes.T
    err=abs(abs(local)-half)
    require((err.min(axis=1)<1.e-4).all(),"unregistered reference normal")
    ax=err.argmin(axis=1)
    sign=(local[np.arange(len(v)),ax]>=0).astype(int)
    return hit,good,ax*2+sign,axes[ax]*(2.*sign-1.)[:,None]

def summary(rows):
    result={k:stats(rows,k) for k in ("old","all","selected")}
    for name in rows[0]["topology"]:
        entries=[r["topology"][name] for r in rows]
        counters={k:sum(s[k] for s in entries) for k in entries[0]}
        counters.update(usable=sum(s["triangles"]>0 for s in entries),
                        with_clean=sum(s["clean"]>0 for s in entries),
                        clean_ratio=counters["clean"]/max(1,counters["triangles"]))
        result[name]=counters
    return result
def evaluate(tag,folder,data):
    from bundle_score import truth
    from camera_eval import reference
    dest=folder/"topology"
    inv=get(dest/"index.json")
    require(inv["sources"]==identity(tag) and inv["index"]==sha(folder/"index.json"),"mismatched poses")
    rows=[]
    for k,z,key,m in truth(tag):
        d=data[k]
        arr=raw(folder,d)
        p=dest/d["points"]
        require(sha(p)==inv["files"][k],"different topology")
        v=arr["v"][arr["strict"]]
        require(m or len(v)==0,"meshed flat")
        obj=(m,reference(m)) if m else None
        width=d["shape"][1]
        r=dict(i=k,range_mm=z,key=key,positive=bool(m),topology={})
        for label,vertices in (("all",arr["v"]),("old",arr["old"]),("selected",v)):
            r[label]=accuracy(vertices,obj,width) if m else dict(n=len(vertices))
        ref=match(v,*obj,width) if len(v) else None
        with np.load(p,allow_pickle=False) as ids:
            for name in ids:r["topology"][name]=quality(v,ids[name],ref)
        rows.append(r)
    require(len(data)==len(rows),"wrong count")
    stats={"all":summary(rows)}
    for z in (500,1000,2000,3000):stats[str(z)]=summary([e for e in rows if e["range_mm"]==z])
    if tag=="matrix":stats["720p"]=summary([r for r in rows if r["range_mm"]>=2000])
    for name,e in stats["all"].items():
        print(name,e if "triangles" in e else {k:v for k,v in e.items() if k!="p10_50_90"})
    print(store(dest/"scores.json",dict(train_only=True,physical=False,source=sha(dest/"index.json"),
         tag=tag,summary=stats,rows=rows),True))
if __name__=="__main__":
    for name in sys.argv[1:]:
        args=archive(name)
        prepare(*args)
        evaluate(*args)

