"""Two-eye visibility check on *raw* VGA Q6 only. No new dimensions published."""
from surface_context import (Path,ROOT,SIM,OUT,datetime,read_pixels,sha,check,np,cv2,save,json,
                             collections,argparse,scenes,accuracy,re,signature,controls,scene,NMIN,sources)
from sample_support import infer
from face_samples_v9 import sample
from optical_meter_v9 import measure
from time import perf_counter

HERE=Path(__file__).resolve()
METHODS=("base","left","shared","narrow")


def frozen():
    names=("face_samples","optical_meter","panel_pose","face_witness","panel_policy","facet_tilt",
           "contest_geometry","contest_mesh","raw_surface","surface_compete")
    deps=[HERE,HERE.with_name("surface_context.py")]
    deps+=[ROOT/"software/host_pc"/(n+"_v9.py") for n in names]
    return {**sources(),**{p.relative_to(ROOT).as_posix():sha(p) for p in deps}}


def extract(data,loc,cam):
    if not loc["found"]:return dict(reason="not_located"),{}
    v,level=infer(data,cam,loc)
    arrays=dict(base=v[level==4])
    if len(arrays["base"])<NMIN:return dict(reason="no_frozen_points"),arrays
    try:
        l,r,q,c=data
        fit=measure((l,r),q,c,cam,loc)
        result,common,strict=sample(data,cam,loc,fit)
    except (ValueError,np.linalg.LinAlgError,cv2.error) as err:
        return dict(reason=str(err) or type(err).__name__),arrays
    arrays.update(left=result,shared=result[common],narrow=result[strict])
    return dict(reason="selected",edge_gap=fit["parallax"]["minimum_gap_on_best_axis_px"],
                overlap=fit["overlap"],desk_support=fit["desk"]["support"]),arrays


def predict(folder,create):
    pins=frozen()
    output={}
    for name,row,loc in scenes():
        images=read_pixels(row["raw"])
        t=perf_counter()
        meta,arrays=extract(images,loc,row["cal"])
        ms=(perf_counter()-t)*1000.
        d=dict(key=row["key"],raw=row["raw"],meta=meta,shape=row["shape"])
        check(signature(images)==row["raw"],"changed raw source")
        if arrays:
            file=folder/(name[:-5]+".npz")
            if create:
                with file.open("xb") as fp:np.savez(fp,**arrays)
            with np.load(file,allow_pickle=False) as z:
                check(set(z.files)==set(arrays),"different point sets")
                for k,a in arrays.items():
                    check(np.array_equal(z[k],a),"different geometry")
                    l,r,q,c=images
                    y,x=a["v"],a["u"]
                    check(np.array_equal(l[y,x],a["gray"]) and np.array_equal(c[y,x],a["conf"])
                          and np.array_equal(q[y,x],a["q"]),"modified point")
                    check(len(a)<2 or np.min(np.diff(y.astype("i4")*640+x))>=1,"duplicated point")
            d["file"]=sha(file)
        if create:
            with (folder/"time.log").open("a",encoding="ascii") as f:f.write(f"{name} {ms:.6f}\n")
        output[name]=d
        if len(output)%40==0:print(datetime.now(),len(output),flush=True)
    check(frozen()==pins and len(output)==572,"input manifest")
    timing=(folder/"time.log").read_text().splitlines()
    check([t.split()[0] for t in timing]==list(output) and
          all(np.isfinite(float(r.split()[1])) for r in timing),"timing record")
    return dict(files=output,pins=pins,elapsed=sha(folder/"time.log"),physical=False,train_only=True)


def summarize(rows):
    obj=[r for r in rows if r["positive"]]
    flat=len(rows)-len(obj)
    check(all("shared" not in r for r in rows if not r["positive"]),"false flat")
    def good(r,k):return r.get(k,{}).get("n",0)>=NMIN
    def summary(sample):
        out={}
        for m in METHODS:
            used=[r[m] for r in sample if good(r,m)]
            points=sum(a["n"] for a in used)
            z=dict(used=len(used),points=points,miss=sum(not a["hit"] for a in used))
            for k in ("purity","coverage","p50_mm","p90_mm","d_med_px","within025","yield025","n"):
                vals=[r[k] for r in used if k in r]
                z[k]=np.percentile(vals,[10,50,90]).tolist() if vals else []
            out[m]=z
        return out
    comparable=[r for r in obj if all(good(r,m) for m in METHODS)]
    return dict(total=len(obj),flat=flat,all=summary(obj),same=summary(comparable),matched=len(comparable),
                reasons=dict(collections.Counter(x["reason"] for x in obj)))


def evaluate(folder,idx):
    groups=collections.defaultdict(list)
    rows=[]
    env=controls()
    for name,item in idx["files"].items():
        scope,group,i=item["key"]
        z,truth=scene(item,env)
        row=dict(key=item["key"],depth=z,positive=truth is not None,reason=item["meta"]["reason"])
        if "file" in item:
            path=folder/(name[:-5]+".npz")
            check(sha(path)==item["file"],"altered stored points")
            with np.load(path,allow_pickle=False) as bank:
                for k,v in bank.items():
                    if truth is None:row[k]=dict(n=len(v))
                    else:
                        a=accuracy(v,truth,640)
                        if len(v):a["within025"]=a.get("inlier025",0)/len(v)
                        a["yield025"]=a.get("inlier025",0)/len(truth[1][0])
                        row[k]=a
        rows.append(row)
        for key in ("all",group,str(z)):groups[scope+"."+key].append(row)
    summary={k:summarize(v) for k,v in sorted(groups.items())}
    return dict(run=folder.name,index=sha(folder/"index.json"),summary=summary,rows=rows,
                train_only=True,physical=False,published_dimensions=False)


if __name__=="__main__":
    cv2.setNumThreads(1)
    parser=argparse.ArgumentParser()
    parser.add_argument("--check",type=Path)
    args=parser.parse_args()
    if args.check:
        out=args.check.resolve()
        check(out.parent==OUT and re.fullmatch(r"panel_points_\d{8}_\d{6}_\d{6}\.json",out.name),"path")
        folder=SIM/out.stem
    else:
        folder=SIM/("panel_points_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
        folder.mkdir()
        out=OUT/(folder.name+".json")
    print(folder,flush=True)
    idx=predict(folder,not args.check)
    if not args.check:save(folder/"index.json",idx)
    check(idx==json.loads((folder/"index.json").read_bytes()),"index")
    report=evaluate(folder,idx)
    if not args.check:save(out,report)
    check(report==json.loads(out.read_bytes()),"comparison")
    for k,r in report["summary"].items():
        if k.endswith(".all"):print(k,r["matched"],r["total"],r["reasons"])
    print("PASS",out,sha(out))
