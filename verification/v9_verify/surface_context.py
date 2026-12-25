"""Quality versus measured surface coverage. No complete-mesh assumption.
All methods use the same candidate location. Source measurements are never
averaged, extrapolated, copied to neighbouring rays or corrected from labels.
"""
from desk_dev_source import (Path,ROOT,SIM,OUT,STORE,datetime,verified,read_pixels,sha,check,np,cv2,
                             save,json,collections,argparse)
from sample_support import controls,scene,accuracy,parent,PIN,signature
from surface_points_v9 import (vertices,support,masks,compatible,radiometry,NMIN,reliable,VERSION)
from hashlib import sha256
import re
HERE=Path(__file__).resolve()
ROWS=OUT/"row_vote_20261220_224955_612324.json"
ROW_PIN="3e024339cf026171086133feb3e0ad4e7aff15b1155a3e2052881aabad92226b"
METHODS=("photometric","spatial","coherent","contrast","supported","combined","dense","anchored")


def sources():
    fs=[HERE,HERE.with_name("desk_dev_source.py"),HERE.with_name("sample_support.py"),ROWS,STORE/"index.json"]
    fs.extend(ROOT/"software/host_pc"/(n+"_v9.py") for n in ("surface_compete","raw_surface","surface_points"))
    return {p.relative_to(ROOT).as_posix():sha(p) for p in fs}


def scenes():
    bank,index=parent(PIN)
    replacement=SIM/ROWS.stem/"predictions.json"
    check(sha(ROWS)==ROW_PIN and sha(replacement)==json.loads(ROWS.read_bytes())["source"],"changed row test")
    changes=json.loads(replacement.read_bytes())["predictions"]
    for name,row in verified().items():
        a=index["files"][name]
        check(row["raw"]==a["input"] and sha(bank/name)==a["sha256"],"changed inputs")
        loc=changes.get(name) or json.loads((bank/name).read_bytes())["final"]
        yield name,row,loc


def measure(images,cam,loc):
    l,r,q,c=images
    sl,g=masks(l,r,q,c,cam,loc)
    core=g["spatial"]
    a=g["confirmed"]
    z=q[sl]
    p=support(z,core)
    flat=compatible(l,r,q,sl,radiometry(l,r,q,c))&core&~a
    # The brightness test alone cannot confirm absolute depth. For a third
    # context comparison also require a valid symmetric pair along one axis.
    u=np.pad(np.where(core,z,0).astype("i4"),2)
    w,h=z.shape[1],z.shape[0]
    ok=np.zeros_like(a)
    for x,y in ((2,0),(0,2),(2,2),(2,-2)):
        t=u[2+y:2+y+h,2+x:2+x+w]
        b=u[2-y:2-y+h,2-x:2-x+w]
        ok|=(t>0)&(b>0)&(abs(t-b)<=np.maximum(64,z.astype("i4")>>4))&(abs(t+b-2*z.astype("i4"))<=16)
    layers=[a,core,a&p,flat,p&flat,a|(p&flat),a|flat,a|(flat&ok)]
    v=vertices(l,q,c,cam,sl,core)
    bits=np.zeros(len(v),"u1")
    for i,m in enumerate(layers):
        check(not np.any(m&~core),"extrapolated point")
        bits[m[core]]|=np.uint8(1<<i)
    return v,bits


def predict(folder,create):
    pinned=sources()
    out={}
    for name,row,loc in scenes():
        key=row["key"]
        r=dict(key=key,shape=row["shape"],raw=row["raw"],located=loc["found"])
        if loc["found"]:
            images=read_pixels(row["raw"])
            v,b=measure(images,row["cal"],loc)
            check(signature(images)==row["raw"],"changed frame")
            path=folder/(name[:-5]+".npz")
            if create:
                with path.open("xb") as f:np.savez(f,vertices=v,mask=b)
            with np.load(path,allow_pickle=False) as z:
                check(np.array_equal(v,z["vertices"]) and np.array_equal(b,z["mask"]),"different observations")
            r["file"]=sha(path)
        out[name]=r
        if len(out)%100==0:print(datetime.now(),len(out),flush=True)
    check(len(out)==572 and pinned==sources(),"incomplete")
    return dict(files=out,method=VERSION,layers=list(METHODS),physical=False,train_only=True,sources=pinned)


def compare(data):
    pos=[a for a in data if a["positive"]]
    neg=[a for a in data if not a["positive"]]
    result=dict(n=len(pos),flat=len(neg))
    for m in METHODS:
        def used(r):return r.get(m,{}).get("n",0)>=NMIN
        good=[r[m] for r in pos if used(r)]
        total=sum(t["n"] for t in good)
        correct=sum(t["hit"] for t in good)
        joint=sum(t.get("inlier025",0) for t in good)
        stats=dict(n=len(good),flat=sum(used(r) for r in neg),points=total,hit=correct,joint=joint,
                   purity=correct/total if total else None,joint_fraction=joint/total if total else None)
        for k in ("purity","coverage","n","p50_mm","d_med_px","p90_mm","within025","yield025"):
            a=[v[k] for v in good if v.get(k)!=None]
            stats["scene_"+k]=np.percentile(a,[10,50,90]).tolist() if a else None
        stats["zero_hits"]=sum(z["hit"]==0 for z in good)
        stats["yield_all_pct"]=float(100.*sum(t["yield025"] for t in good)/len(pos)) if pos else None
        result[m]=stats
    return result


def evaluate(folder,idx):
    env=controls()
    rows=[]
    groups=collections.defaultdict(list)
    for name,r in idx["files"].items():
        scope,g,i=r["key"]
        z,t=scene(r,env)
        result=dict(key=r["key"],range=z,positive=t is not None)
        if r["located"]:
            path=folder/(name[:-5]+".npz")
            check(sha(path)==r["file"],"changed evidence")
            with np.load(path,allow_pickle=False) as obs:v,b=obs["vertices"],obs["mask"]
            for j,k in enumerate(METHODS):
                a=v[(b&(1<<j))!=0]
                if not t:
                    result[k]=dict(n=len(a))
                    continue
                s=accuracy(a,t,r["shape"][1])
                n=s.get("inlier025",0)
                s["yield025"]=n/len(t[1][0])
                s["within025"]=n/len(a) if len(a) else None
                result[k]=s
        rows.append(result)
        for label in ("all",g,str(z)):groups[scope+"."+label].append(result)
    stat={k:compare(v) for k,v in sorted(groups.items())}
    for k in stat:
        check(not any(stat[k][m]["flat"] for m in METHODS),"printed target appeared")
    return dict(folder=folder.name,train_only=True,physical=False,index=sha(folder/"index.json"),
                summary=stat,rows=rows)


def main():
    cv2.setNumThreads(1)
    a=argparse.ArgumentParser()
    a.add_argument("--check",type=Path)
    args=a.parse_args()
    if args.check:
        path=args.check.resolve()
        check(path.parent==OUT and re.fullmatch(r"point_layers_\d{8}_\d{6}_\d{6}\.json",path.name),"path")
        folder=SIM/path.stem
    else:
        folder=SIM/("point_layers_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
        folder.mkdir()
        path=OUT/(folder.name+".json")
    print(folder,flush=True)
    idx=predict(folder,not args.check)
    if not args.check:save(folder/"index.json",idx)
    check(idx==json.loads((folder/"index.json").read_bytes()),"different index")
    report=evaluate(folder,idx)
    if not args.check:save(path,report)
    check(report==json.loads(path.read_bytes()),"different result")
    for k in ("legacy.all","transfer.all","nominal.all","wire.all"):
        r=report["summary"][k]
        print(k,*[(n,r[n]["n"],round(r[n]["yield_all_pct"],2)) for n in METHODS])
    print("PASS",path,sha(path))


if __name__=="__main__":main()
