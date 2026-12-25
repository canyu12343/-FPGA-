"""Read sealed geometric TRAIN predictions. Truth, grouping and scores live here only."""
from camera_predictions import (audit as verify_predictions,sha,save,ROOT,SIM,np,json,Path,datetime,check,cv2,
                                read_pair,verify,hashes as inputs)
from transfer_train import pose,uv,outline,trace,NAMES
from compare_runtime_fit import score,LEVELS
from collections import Counter
from udp_contest_v9 import reliable
import argparse
HERE=Path(__file__).resolve()
OUT=ROOT/"verification/board_test_kit/results_v9"


def reference(m):
    cam=m["cam"]
    projected=uv(outline(m),cam,0,0)
    x0,y0=np.floor(projected.min(0)).astype(int)
    x1,y1=np.ceil(projected.max(0)).astype(int)
    y,x=np.mgrid[y0:y1+1,x0:x1+1]
    xh=(x-cam["cx"])/cam["fx"]
    yh=(y-cam["cy"])/cam["fy"]
    good,z,_,_=trace(xh,yh,0.,pose(m))
    px=x[good]
    py=y[good]
    d=z[good]
    p=np.column_stack((xh[good]*d,yh[good]*d,d))
    return px,py,cam["fx"]*cam["baseline_mm"]/d+cam["d_cx"],p.mean(0),np.r_[x0,y0,x1,y1]


def location(pos,ref,box):
    if not pos["found"]:return dict(found=False,localized=False,reason=pos["reason"])
    a=np.asarray(pos["box"])
    area=lambda b:np.prod(np.maximum(0,b[2:]-b[:2]+1))
    inter=area(np.r_[np.maximum(a[:2],box[:2]),np.minimum(a[2:],box[2:])])
    iou=float(inter/(area(a)+area(box)-inter))
    return dict(found=True,iou=iou,localized=iou>=.5,
                surface_mm=float(np.linalg.norm(ref-pos["xyz_mm"])),
                bias_mm=(np.array(pos["xyz_mm"])-ref).tolist())


def evaluate(pred,raw,mask,m,kind):
    raised=kind!="print"
    out=dict(kind=kind,z=m["z"],raised=raised)
    first=pred["primary"]
    pos=pred["position"]
    main=pred["fit"]
    proposal=pred["panel"]
    ready="quality" in main
    if ready:verify(main["quality"],main["dimensions_mm"],m["cam"])
    full=proposal["supported"]
    def compare(dims,accepted,why):
        stats=dict(solved=dims is not None,released=bool(accepted))
        check(not accepted or dims is not None,"released missing geometry")
        if not accepted:stats["reason"]=why
        if dims is not None and raised:
            stats.update(score(dict(solved=True,dims=dims),dict(truth=m["dims"],z=m["z"])))
        return stats
    out["primary"]=compare([first[k] for k in ("L_mm","W_mm","H_mm")] if first.get("valid") else None,
                           False,"pre_gate")
    out["meter"]=compare(main.get("dimensions_mm"),ready,main.get("reason"))
    q=proposal.get("q")
    out["panel"]=compare([max(q[3:5]),min(q[3:5]),q[5]] if q else None,full,proposal.get("reject"))
    out["either"]=out["meter"] if ready else out["panel"]
    if raised:
        x,y,disparity,ref,box=reference(m)
        good=reliable(raw,mask)[y,x]
        err=abs(raw[y,x][good].astype(float)/64.-disparity[good])
        out["depth"]=dict(count=len(x),trusted=int(good.sum()),mae=float(err.mean()) if err.size else None)
        out["location"]=location(pos,ref,box)
        if ready:out["center_mm"]=float(np.linalg.norm(np.array(main["xyz_mm"])-m["center"]))
    else:out["location"]=dict(found=pos["found"])
    if first.get("valid"):
        axes,_,_,b=pose(m)
        out["angle_deg"]=float(np.degrees(np.arccos(np.clip(axes[2]@first["plane_n"],-1.,1.))))
        out["support_error_mm"]=float(first["plane_d"]-b)
    return out


def quant(x):
    v=[f for f in x if f is not None]
    return np.round(np.percentile(v,[50,90],axis=0),5).tolist() if v else None


def summary(rows):
    res={}
    for name,subset in [("all",rows),*((k,[r for r in rows if r["kind"]==k]) for k in NAMES[1:]),
                        *((str(z),[r for r in rows if r["z"]==z]) for z in LEVELS)]:
        pos=[r for r in subset if r["raised"]]
        neg=[r for r in subset if not r["raised"]]
        locations=[r["location"] for r in pos]
        t=dict(n=len(pos),flat=len(neg),found=sum(x["found"] for x in locations),
               localized=sum(x["localized"] for x in locations),
               flat_found=sum(r["location"]["found"] for r in neg),
               surface_mm=quant(x.get("surface_mm") for x in locations),
               table_angle=quant(r.get("angle_deg") for r in pos),
               visible_object_mae=quant(r["depth"]["mae"] for r in pos))
        for method in ("primary","meter","panel","either"):
            v=[r[method] for r in pos]
            a=[x for x in v if x["released"]]
            correct=sum(x["passed"] for x in a)
            t[method]=dict(numeric=sum(x.get("passed",False) for x in v),solved=sum(x["solved"] for x in v),
                           correct=correct,wrong=len(a)-correct,refused=len(v)-len(a),
                           false=sum(r[method]["released"] for r in neg),
                           errors=quant(x.get("pct") for x in v),
                           reasons=dict(Counter(x["reason"] for x in v if not x["released"])))
        res[name]=t
    return res


def entries(folder):
    source=verify_predictions(folder)
    design=json.loads((SIM/source["images"]/"train.json").read_bytes())["design"]
    for name,files in source["files"].items():
        pred=json.loads((folder/(Path(name).stem+".json")).read_bytes())
        n,k=Path(name).stem.split("_")
        pair=read_pair(SIM/source["inputs"],source["images"],name)
        yield name,files,pair,pred,design[int(n)],k


def run(folder):
    rows=[]
    for name,files,pair,pred,m,kind in entries(folder):
        rows.append(dict(file=name,receipt=files["output"],**evaluate(pred,*pair[2:],m,kind)))
    check(len(rows)==120 and len({r["file"] for r in rows})==120,"missing inputs")
    files=[HERE,HERE.with_name("compare_runtime_fit.py")]
    return dict(train_only=True,field_verified=False,station_changed=False,reference="visible raster centroid",
                sources={**inputs(),**{f.relative_to(ROOT).as_posix():sha(f) for f in files}},
                folder=folder.name,source=sha(folder/"predictions.json"),rows=rows,summary=summary(rows))


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    mode=cli.add_mutually_exclusive_group(required=True)
    mode.add_argument("--folder",type=Path)
    mode.add_argument("--check",type=Path)
    args=cli.parse_args()
    cv2.setNumThreads(1)
    if args.check:
        path=args.check
        result=json.loads(path.read_bytes())
        check(run(SIM/result["folder"])==result,"changed scores")
    else:
        result=run(args.folder)
        path=OUT/("camera_eval_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+".json")
        save(path,result)
    print("PASS TRAIN only",path,sha(path))
    for label,data in result["summary"].items():
        print(label,data["localized"],data["n"],data["flat_found"],
              *(tuple(data[f][k] for k in ("numeric","correct","wrong","false")) for f in ("primary","meter","panel","either")))
