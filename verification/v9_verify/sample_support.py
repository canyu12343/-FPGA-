"""Measure raw foreground selection against visible TRAIN pixels, independently of box fitting.

All geometry references are built after the prediction index. Nominal and
offset observe identical arrays with different assumed calibrations. The
reference for both is the physical (nominal) stereopair.
"""
from face_trial import (np,cv2,Path,json,sha,ROOT,OUT,SIM,check,signature,frames,save,
    re,datetime,collections,argparse,dump,N,BASE,CONTROLS,checked_bank,parent,seal)
from quality_bank import observations
from surface_bank import legacy_ref,TRAIN,PACK,reference
from panel_controls import audit
from raw_surface_v9 import masks,vertices,NMIN,VERSION,ply
from hashlib import sha256
HERE=Path(__file__).resolve()
PIN=OUT/"optical_meter_20261220_204543_448937.json"
NAMES=("rectangle","elevated","spatial","confirmed")


def inputs():
    files=[PIN,HERE,HERE.with_name("face_trial.py"),HERE.with_name("surface_bank.py"),
        HERE.with_name("camera_eval.py"),ROOT/"software/host_pc/raw_surface_v9.py"]
    return {**seal(),**{p.relative_to(ROOT).as_posix():sha(p) for p in files}}


def infer(data,cam,loc):
    l,r,q,c=data
    sl,parts=masks(l,r,q,c,cam,loc)
    check(tuple(parts)==NAMES,"unknown variant")
    v=vertices(l,q,c,cam,sl,parts["rectangle"])
    level=np.zeros(parts["rectangle"].shape,"u1")
    for k,name in enumerate(NAMES):
        m=parts[name]
        check((level[m]==k).all(),"non-monotone filter")
        level[m]+=1
    levels=level[parts["rectangle"]]
    check(len(v)==len(levels),"wrong size")
    return v,levels


def predict(folder,review=False):
    src=inputs()
    bank,index=parent(PIN)
    pred={}
    for target in BASE:
        root,g=checked_bank(target)
        for key,data,cam in frames(CONTROLS,g["groups"]):
            name="_".join(map(str,key))
            p=name+".json"
            a=index["files"][p]
            check(a["key"]==list(key) and signature(data)==a["input"] and
                  sha(bank/p)==a["sha256"] and sha(root/p)==a["prior"],"wrong data")
            original=json.loads((root/p).read_bytes())
            loc=json.loads((bank/p).read_bytes())["final"]
            check(cam==original["camera"],"optics mismatch")
            row=dict(key=list(key),raw=a["input"],location=a["sha256"],shape=list(data[0].shape),
                     located=loc["found"],fitted="dimensions_mm" in original["prior"])
            if loc["found"]:
                f=folder/(name+".npz")
                v,l=infer(data,cam,loc)
                if not review:
                    with f.open("xb") as fh:np.savez(fh,vertices=v,level=l)
                with np.load(f,allow_pickle=False) as z:
                    check(np.array_equal(z["vertices"],v) and np.array_equal(z["level"],l),"array mismatch")
                accepted=v[l==4]
                row["points"]=len(accepted)
                row["ply"]=(sha256(ply(accepted)).hexdigest() if len(accepted)>=NMIN else None)
                row["file"]=sha(f)
                check(signature(data)==a["input"],"modified data")
            check(name not in pred,"duplicate input")
            pred[name]=row
            if len(pred)%100==0:print(datetime.now(),len(pred),flush=True)
    check(len(pred)==sum(N.values()) and inputs()==src,"incomplete prediction")
    return dict(files=pred,sources=src,version=VERSION,physical=False,train_only=True)


def controls():
    q=json.loads((TRAIN/"predictions.json").read_bytes())
    return dict(legacy={(t["group"],t["index"]):t for t,_ in observations()},
                layout=json.loads((PACK/"design.json").read_bytes())["training"],
                transfer=json.loads((SIM/q["images"]/"train.json").read_bytes())["design"],
                stress=audit(CONTROLS)["design"])


def scene(row,env):
    k,g,i=row["key"]
    if k in ("wire","legacy"):
        item=env["legacy"][g,i]
        a=item["info"]
        if not a["raised"]:return a["z"],None
        if g in ("carton","white"):
            t=env["layout"][i]
            c=t["cam"]
            ctr=t["z"]*np.array([t["du"]/c["fx"],t["dv"]/c["fy"],1.])
            m=dict(t,center=ctr.tolist(),tilt=t["pitch"],roll=0.)
        else:
            m=dict(cam=item["cam"],dims=a["truth"],yaw=a["yaw"],tilt=a["pitch"],roll=0.,center=[0.,0.,a["z"]])
        truth=reference(m)
        check(np.allclose(legacy_ref(item,tuple(row["shape"]))[0],truth[3],atol=.031),"different model")
        return a["z"],(m,truth)
    t=env["transfer" if k=="transfer" else "stress"][i]
    return t["z"],(None if g=="print" else (t,reference(t)))


def accuracy(v,truth,w):
    model,(x,y,d,_,_)=truth
    cam=model["cam"]
    order=x.astype("i8")+y.astype("i8")*w
    check(np.all(np.diff(order)>0),"non-raster reference")
    keys=v["u"].astype("i8")+v["v"].astype("i8")*w
    idx=np.searchsorted(order,keys)
    idx=np.minimum(idx,len(order)-1)
    correct=order[idx]==keys
    n=int(correct.sum())
    result=dict(n=len(v),hit=n,purity=n/len(v) if len(v) else None,coverage=n/len(x))
    if n:
        jj=idx[correct]
        z=cam["fx"]*cam["baseline_mm"]/(d[jj]-cam["d_cx"])
        xyz=np.column_stack(((x[jj]-cam["cx"])*z/cam["fx"],(y[jj]-cam["cy"])*z/cam["fy"],z))
        err=np.linalg.norm(v["xyz"][correct]-xyz,axis=1)
        de=v["q"][correct].astype("f")/64.-d[jj]
        result.update(p50_mm=float(np.median(err)),p90_mm=float(np.percentile(err,90)),
                   d_med_px=float(np.median(abs(de))),inlier025=int((abs(de)<=.25).sum()))
    return result


def summarize(rows):
    def group(t):
        a=[r for r in t if r["raised"]]
        result=dict(n=len(a),flat=len(t)-len(a),located=sum(r["located"] for r in a),fits=sum(r["fitted"] for r in a))
        for method in NAMES:
            use=[r for r in a if r.get(method,{}).get("n",0)>=NMIN]
            m=[r[method] for r in use]
            flat=sum(1 for r in t if not r["raised"] and r.get(method,{}).get("n",0)>=NMIN)
            total=sum(s["n"] for s in m)
            def pct(key):
                xs=[s[key] for s in m if key in s]
                return np.percentile(xs,[10,50,90]).tolist() if xs else None
            stats=dict(usable=len(use),without_fit=sum(not x["fitted"] for x in use),false_flat=flat,points=total,
                    overall_purity=sum(s["hit"] for s in m)/total if total else None,
                    fraction_025=sum(s.get("inlier025",0) for s in m)/total if total else None,
                    purity95=sum(s["purity"]>=.95 for s in m),pure99=sum(s["purity"]>=.99 for s in m),
                    missing_precision=sum("p50_mm" not in s for s in m))
            for k in ("purity","coverage","p50_mm","p90_mm","n","d_med_px"):stats[k]=pct(k)
            result[method]=stats
        return result
    return {k+"."+label:group([r for r in rows if r["scope"]==k and
            (label=="all" or str(r["z"])==label or r["group"]==label)]) for k in sorted(N)
        for label in sorted({"all"}|{str(r[a]) for r in rows if r["scope"]==k for a in ("group","z")})}


def evaluate(folder,index):
    env=controls()
    rows=[]
    for name,r in index["files"].items():
        k,g,i=r["key"]
        z,ref=scene(r,env)
        row=dict(scope=k,group=g,index=i,z=z,raised=ref is not None,located=r["located"],fitted=r["fitted"])
        if r["located"]:
            p=folder/(name+".npz")
            check(sha(p)==r["file"],"array hash")
            with np.load(p,allow_pickle=False) as f:v,l=f["vertices"],f["level"]
            for j,method in enumerate(NAMES):
                w=v[l>=j+1]
                row[method]=accuracy(w,ref,r["shape"][1]) if ref else dict(n=len(w))
        rows.append(row)
    return dict(folder=folder.name,index=sha(folder/"index.json"),version=VERSION,train_only=True,
                real=False,blind=False,min_samples=NMIN,rows=rows,summary=summarize(rows))


def main():
    p=argparse.ArgumentParser()
    opt=p.add_mutually_exclusive_group()
    opt.add_argument("--check",type=Path)
    opt.add_argument("--references",action="store_true")
    args=p.parse_args()
    cv2.setNumThreads(1)
    if args.references:
        env=controls()
        m=parent(PIN)[1]
        for a in m["files"].values():
            k,g,i=a["key"]
            if k in ("legacy","wire"):
                cam=env["legacy"][g,i]["cam"]
                w=640 if cam["fx"]<900 else 1280
                scene(dict(key=a["key"],shape=[480 if w==640 else 720,w]),env)
        print("PASS reference alignment")
        return
    if args.check:
        path=args.check.resolve()
        check(path.parent==OUT and re.fullmatch(r"foreground_\d{8}_\d{6}_\d{6}\.json",path.name),"receipt")
        folder=SIM/path.stem
    else:
        folder=SIM/("foreground_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
        folder.mkdir()
        print(folder,flush=True)
        path=OUT/(folder.name+".json")
    index=predict(folder,bool(args.check))
    if args.check:check(index==json.loads((folder/"index.json").read_bytes()),"different archive")
    else:save(folder/"index.json",index)
    result=evaluate(folder,index)
    if args.check:check(result==json.loads(path.read_bytes()),"changed scores")
    else:save(path,result)
    for k in sorted(N):
        a=result["summary"][k+".all"]
        for mode in NAMES:
            v=a[mode]
            print(k,mode,v["usable"],v["without_fit"],v["purity"],v["p50_mm"],v["false_flat"])
    print("PASS",path,sha(path))


if __name__=="__main__":main()

