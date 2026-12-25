"""Joint support transfer on sealed development inputs. Evaluation stays outside both solvers."""
from quality_bank import *
from panel_trial import paired,scene,hashes as original,solve as faces
from desk_trial import plane_error,describe
from edge_bundle_v9 import geometry
from desk_registration_v9 import transport
from distributed_desk_v9 import plane
from collections import Counter
import argparse
HERE=Path(__file__).resolve()


def hashes():
    files=[HERE,HERE.with_name("test_distributed_desk.py"),ROOT/"software/host_pc/distributed_desk_v9.py"]
    return {**original(),**{p.relative_to(ROOT).as_posix():sha(p) for p in files}}


def infer(data,cam,m,t):
    if "q" not in t and not m.get("valid"):return dict(error="no_observed_box")
    orig=geometry(m,cam) if m.get("valid") else None
    alt=scene(t,cam) if "q" in t else None
    q,s=orig or alt
    noise=float(m["desk_noise_px"] if orig else t["data"]["noise"])
    new,proof=plane(data[:2],*data[2:],q,s,noise)
    out=dict(normal=new[0].tolist(),distance=float(new[1]),support=proof,noise=noise)
    if orig:
        try:out["primary"]=transport(q,s,new).tolist()
        except ValueError as exc:out["proposal_error"]=str(exc)
    if alt:
        try:
            start=transport(*alt,new)
            seed=dict(q=start.tolist(),normal=out["normal"],distance=out["distance"],data=out)
            out["panel_start"]=start.tolist()
            out["panel"]=faces(data,cam,seed)
        except ValueError as exc:out["panel_error"]=str(exc)
    return out


def predict(item,m,t):
    try:return infer(raster(item),item["cam"],m,t)
    except (ValueError,np.linalg.LinAlgError,cv2.error) as exc:return dict(error=str(exc))


def evaluate(item,m,pred,plan):
    r=row(item,m)
    r["prediction"]=pred
    r["primary"]=describe(pred.get("primary"),item["info"])
    r["panel"]=describe(pred.get("panel",{}).get("q"),item["info"])
    if "normal" in pred and r["raised"]:
        meta=plan[r["index"]] if item["group"] in ("carton","white") else item["info"]
        r["desk_error"]=plane_error(pred["normal"],pred["distance"],meta,item["cam"])
        r["epi_error"]=pred["support"]["shift_y_px"]-meta.get("epiy",0.)
    return r


def summary(rows):
    out={}
    for name,group in sets(rows):
        s=out[name]=dict(reasons=dict(Counter(r["prediction"].get("error","ok") for r in group)))
        pos=[t for t in group if t["raised"] and "desk_error" in t]
        if pos:
            for k in ("angle","center_error_pct","epi_error"):
                errors=[abs(t[k] if k=="epi_error" else t["desk_error"][k]) for t in pos]
                s[k]=np.round(np.percentile(errors,[50,95]),6).tolist()
        for key in ("primary","panel"):
            t=[dict(r,score=r[key].get("score")) for r in group]
            def gate(r):
                if not r[key]["solved"]:return False
                if key=="primary":return r["released"]
                a=r["prediction"]["panel"]
                return bool(a.get("roof") and len(a["shared"])>=2 and a["stress"]["within"] and min(a["proof"]["gains"])>0)
            s[key]=counts(t,gate)
            s[key]["solved"]=sum(r["raised"] and r[key]["solved"] for r in group)
    return out


def audit(bank):
    if bank["sources"]!=hashes() or bank["pin"]!=metadata() or len(bank["rows"])!=360:raise ValueError("bad seals")
    plan=json.loads((PACK/"design.json").read_bytes())["training"]
    for (item,m,t),v in zip(paired(),bank["rows"],strict=True):
        if evaluate(item,m,v["prediction"],plan)!=v:raise ValueError("changed row")
    if summary(bank["rows"])!=bank["summary"]:raise ValueError("changed score")


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("--check")
    args=cli.parse_args()
    cv2.setNumThreads(1)
    if args.check:
        path=Path(args.check)
        bank=json.loads(path.read_bytes())
        audit(bank)
    else:
        path=OUT/("distributed_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+".json")
        print(path,flush=True)
        hs=hashes()
        rows=[]
        plan=json.loads((PACK/"design.json").read_bytes())["training"]
        for item,m,t in paired():
            pred=predict(item,m,t)
            rows.append(evaluate(item,m,pred,plan))
            if len(rows)%20==0:print(datetime.now(),len(rows),flush=True)
        bank=dict(train_only=True,field_verified=False,station_policy_changed=False,pin=metadata(),
                  sources=hs,rows=rows,summary=summary(rows))
        audit(bank)
        save(path,bank)
    print("PASS distributed",path,sha(path))
    for k in ("near_vga","photo","texture","far_vga","carton","white","all"):
        print(k,bank["summary"][k])
