"""Projected surface heights in both eyes, on a sealed bank of fitted poses.
All decisions in predict() are completed before score() reads the labels.
"""
from surface_context import (ROOT,OUT,SIM,Path,datetime,scenes,read_pixels,check,sha,sources,signature,json,
    controls,scene,save,np,cv2,collections,argparse,re)
from mixed_panel import inputs as parent
from parallax_field_v9 import grid,field,take,measured,require,reliable,METHOD
from relief_control import flat_copy
from temporal_report import err,LIMITS
from contest_precision_v9 import FACTOR
HERE=Path(__file__).resolve()
BASE=SIM/"mixed_panel_20261220_235902_165297"
KEY="1d0d373f58ac9657ecdb8bc474b80d94dc2dbaae3d36ebfa8a5b1f12e4c609e7"
def evaluate(images,q6,flags,cam,loc,fit):
    from stereo_support_v9 import localize
    from panel_policy_v9 import common_region,pose
    status={"name":METHOD}
    try:
        require(loc["found"] and "q" in fit,"no_candidate")
        world,s,sd=localize(images,np.where(reliable(q6,flags),q6,65535).astype("<u2"),flags,cam,loc)
        n,b,basis,params=world
        require(np.linalg.norm(n-np.array(fit["normal"]))<1e-9 and abs(b-fit["distance_mm"])<1.e-7,
                "mismatched_support")
        q=np.array(fit["q"],float)
        results=fit["fit"]
        require(.42<results["blur"]<1.8 and abs(s["shift_y_px"])<.5,"blur_or_motion")
        dy=s["shift_y_px"]
        uncertainty=s["sigma_px"],s["sigma_y_px"]
        planar=flat_copy(images[0],world,dy)
        mid=grid(q,world,q6.shape,.5)
        work=take(mid,results["blur"],world,q6.shape,dy)
        status["flat"]=field((images[0],planar),work,dy,uncertainty)
        status["image"]=field(images,work,dy,uncertainty)
        side=grid(q,world,q6.shape,0.)
        status["raw"]=measured(q6,flags,side,params[-1],sd,s["sigma_px"])
        status["overlap"]=common_region(loc,pose(fit,cam)[1],q6.shape)
        status["corroborated"]=bool(status["image"]["relief"] and status["raw"]["relief"])
        # Strictest one-percent nominal budget at all distances, only for comparison.
        status["conditional"]=bool(status["corroborated"] and results["converged"] and
                           0.<min(results["sensitivity"]) and FACTOR*max(results["sensitivity"])<1.)
    except (ValueError,np.linalg.LinAlgError,cv2.error,FloatingPointError) as e:
        if str(e)=="mismatched_support":raise
        status["reject"]=str(e) or type(e).__name__
    return status


def manifest():
    files=[HERE,HERE.with_name("relief_control.py"),HERE.with_name("test_parallax_field.py"),
           ROOT/"software/host_pc/parallax_field_v9.py",BASE/"index.json"]
    check(sha(files[-1])==KEY,"not sealed poses")
    return {**parent(),**{f.relative_to(ROOT).as_posix():sha(f) for f in files}}


def predict(folder,write):
    pinned=manifest()
    bank=json.loads((BASE/"index.json").read_bytes())
    check(bank["sources"]==parent() and bank["train_only"] and not bank["physical"],"pose source")
    predictions={}
    for key,row,loc in scenes():
        prior=BASE/key
        current=bank["files"][key]
        check(current["raw"]==row["raw"] and sha(prior)==current["sha"],"foreign pose")
        fit=json.loads(prior.read_bytes())
        result=dict(reason=fit.get("reason",fit.get("reject","no_candidate")))
        if "q" in fit:
            left,right,d,c=pixels=read_pixels(row["raw"])
            result=evaluate((left,right),d,c,row["cal"],loc,fit)
            check(signature(pixels)==current["raw"],"measurement mutation")
            result.update(q=fit["q"],converged=fit["fit"]["converged"],stress=fit["fit"]["sensitivity"])
        predictions[key]=dict(key=row["key"],shape=row["shape"],raw=row["raw"],result=result)
        if len(predictions)%50==0:print(len(predictions),flush=True)
    check(pinned==manifest() and len(predictions)==len(bank["files"])==572,"incomplete")
    data=dict(method=METHOD,files=predictions,sources=pinned,train_only=True,physical=False)
    target=folder/"predictions.json"
    if write:save(target,data)
    check(json.loads(target.read_bytes())==data,"changed predictions")
    return target


def summary(entries):
    positive=[e for e in entries if e["positive"]]
    controls=[e for e in entries if not e["positive"]]
    counts={}
    for k in ("pose","photo","sensor","agree","conditional"):
        selected=[e for e in positive if e[k]]
        ng=[e["name"] for e in selected if not e["dims"]["ok"]]
        counts[k]=dict(total=len(selected),good=len(selected)-len(ng),bad=ng,
                       false=[e["name"] for e in controls if e[k]])
    return dict(n=len(positive),flat=len(controls),planar=sum(e["null_tested"] for e in entries),
                false_print=[e["name"] for e in entries if e["null_positive"]],
                coverage={k:sum(e[k] for e in entries) for k in ("image_tested","sensor_tested")},
                counts=counts,rejects=dict(collections.Counter(e["why"] for e in entries if e["why"])))


def score(target):
    raw=json.loads(target.read_bytes())
    groups=collections.defaultdict(list)
    rows=[]
    env=controls()
    for name,v in raw["files"].items():
        z,ref=scene(v,env)
        r=v["result"]
        observed=r.get("raw",{})
        a=dict(name=name,positive=bool(ref),z=z,pose="q" in r,
            photo=r.get("image",{}).get("relief",False),sensor=observed.get("relief",False),
            agree=bool(r.get("corroborated")),conditional=False,why=r.get("reject") or r.get("reason"),
            null_tested="flat" in r,null_positive=r.get("flat",{}).get("relief",False),
            sensor_tested="raw" in r,image_tested="image" in r)
        if a["pose"]:
            q=r["q"]
            a["conditional"]=bool(r.get("conditional"))
            if ref:
                a["dims"]=err([max(q[3:5]),min(q[3:5]),q[5]],list(ref[0]["dims"]),LIMITS[z])
        rows.append(a)
        scope,g,i=v["key"]
        for k in ("all",scope+"."+g,scope+".all","range."+str(z)):groups[k].append(a)
    return dict(train_only=True,physical=False,released=False,predictions=sha(target),
                groups={k:summary(values) for k,values in groups.items()},rows=rows)


def main():
    cv2.setNumThreads(1)
    parser=argparse.ArgumentParser()
    parser.add_argument("--check",type=Path)
    args=parser.parse_args()
    if args.check:
        receipt=args.check.resolve()
        check(receipt.parent==OUT and re.fullmatch(r"relief_field_\d{8}_\d{6}_\d{6}\.json",receipt.name),"receipt")
        folder=SIM/receipt.stem
    else:
        folder=SIM/("relief_field_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
        folder.mkdir()
        receipt=OUT/(folder.name+".json")
    print(folder,flush=True)
    target=predict(folder,not args.check)
    result=score(target)
    if not args.check:save(receipt,result)
    check(json.loads(receipt.read_bytes())==result,"changed report")
    for k,v in result["groups"].items():
        if k=="all" or k.startswith("range.") or k.endswith(".all"):
            print(k,v["n"],v["flat"],v["planar"],len(v["false_print"]),
                  *(str(t["good"])+"/"+str(t["total"]) for t in v["counts"].values()))
    print("PASS verified all development records",receipt,sha(receipt))


if __name__=="__main__":main()

