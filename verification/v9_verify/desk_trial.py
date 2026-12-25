"""TRAIN-only support refinement. No dimensions, poses or masks supplied to the estimators.
Evaluation of plane parameters is derived from input geometry only AFTER the inference.
"""
from quality_bank import *
from support_refit_v9 import diagnostic
from compare_runtime_fit import score
from edge_trial import summarize
from test_desk_registration import table
import argparse
HERE=Path(__file__).resolve()


def hashes():
    p=[HERE,HERE.with_name("test_desk_registration.py"),HERE.with_name("edge_trial.py"),
       *(ROOT/"software/host_pc"/(k+".py") for k in ("edge_bundle_v9","desk_registration_v9","support_refit_v9"))]
    return {**sources(),**{f.relative_to(ROOT).as_posix():sha(f) for f in p}}


def describe(q,info):
    if q is None:return dict(solved=False)
    r=dict(solved=True,dims=sorted(q[3:5],reverse=True)+[q[5]])
    if info["raised"]:r["score"]=score(r,info)
    return r


def prediction(item,m):
    if not m.get("valid"):return dict(error="no_initial_geometry")
    arrays=raster(item)
    try:return diagnostic(*arrays,item["cam"],m)
    except (ValueError,np.linalg.LinAlgError,cv2.error) as exc:
        return dict(error=str(exc))


def plane_error(n,d,meta,c):
    # The camera looks along Z. Center offset is known to the evaluator only.
    rad=np.deg2rad(meta["pitch"])
    actual=np.array([0.,-np.cos(rad),-np.sin(rad)])
    target=meta.get("dims",meta.get("truth"))
    z=meta["z"]
    center=z*np.array([meta.get("du",0.)/c["fx"],meta.get("dv",0.)/c["fy"],1.])
    b=target[-1]/2-actual@center
    tilt=np.degrees(np.arccos(np.clip(actual@n,-1,1)))
    return dict(angle=float(tilt),center_error_pct=float(100*(d+n@center-target[-1]/2)/b))


def evaluated_row(item,m,pred,plan):
    s=row(item,m)
    t=item["info"]
    record=dict(s,prediction=pred,transport=describe(pred.get("transport"),t),local=describe(pred.get("q"),t))
    truth=plan[item["index"]] if item["group"] in ("carton","white") else t
    if "normal" in pred:
        record["before"]=plane_error(m["plane_n"],m["plane_d"],truth,item["cam"])
        record["after"]=plane_error(pred["normal"],pred["distance_mm"],truth,item["cam"])
        record["epi_error_px"]=float(pred["desk"]["shift_y_px"]-truth.get("epiy",0))
    return record


def collect():
    plan=json.loads((PACK/"design.json").read_bytes())["training"]
    rows=[]
    for item,m in observations():
        pred=prediction(item,m)
        rows.append(evaluated_row(item,m,pred,plan))
        if len(rows)%40==0:print(datetime.now(),len(rows),flush=True)
    return rows


def stats(rows):
    metrics=dict(transport=summarize([dict(t,local=t["transport"]) for t in rows]),refit=summarize(rows))
    for name,g in sets(rows):
        x=[r for r in g if r["raised"] and "before" in r]
        if not x:continue
        def p95(v):return np.round(np.percentile(np.abs(v),[50,95]),6).tolist()
        for key in ("before","after"):
            metrics["refit"][name][key]={k:p95([r[key][k] for r in x]) for k in ("angle","center_error_pct")}
        metrics["refit"][name]["epi_error"]=p95([r["epi_error_px"] for r in x])
    return metrics


def audit(bank):
    if bank["sources"]!=hashes() or bank["pins"]!=metadata() or len(bank["rows"])!=360:raise ValueError("changed source")
    plan=json.loads((PACK/"design.json").read_bytes())["training"]
    for (item,m),r in zip(observations(),bank["rows"]):
        if evaluated_row(item,m,r["prediction"],plan)!=r:raise ValueError("record mismatch")
    if stats(bank["rows"])!=bank["metrics"]:raise ValueError("summary mismatch")


if __name__=="__main__":
    args=argparse.ArgumentParser()
    args.add_argument("--check")
    a=args.parse_args()
    cv2.setNumThreads(1)
    table()
    if a.check:
        target=Path(a.check)
        bank=json.loads(target.read_bytes())
        audit(bank)
    else:
        target=OUT/("desk_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+".json")
        print(target,flush=True)
        start=hashes()
        rows=collect()
        bank=dict(train_only=True,field_verified=False,station_policy_changed=False,sources=start,pins=metadata(),
                  rows=rows,metrics=stats(rows))
        audit(bank)
        save(target,bank)
    print("PASS desk trial",target,sha(target))
    for k in ("near_vga","photo","texture","far_vga","carton","white","all"):
        v=bank["metrics"]["refit"][k]
        print(k,*list(v.values())[:10],v.get("epi_error"))
