"""TRAIN only, no gains from rejected cases counted as published."""
from quality_bank import *
from crease_trial import hashes as base,dataset,describe,PINNED
from roof_guided_v9 import trial
from edge_trial import summarize
from collections import Counter
import argparse
HERE=Path(__file__).resolve()


def hashes():
    files=[HERE,HERE.with_name("test_roof_pair.py"),*(ROOT/"software/host_pc"/(p+".py") for p in ("roof_pair_v9","roof_guided_v9"))]
    return {**base(),**{f.relative_to(ROOT).as_posix():sha(f) for f in files}}


def predict(m,stage,cam,raster):
    try:return trial(*raster,cam,m,stage)
    except (ValueError,cv2.error,np.linalg.LinAlgError) as e:return dict(error=str(e))


def entry(item,m,pred):
    r=row(item,m)
    r["local"]=dict(describe(pred.get("q"),item["info"]),prediction=pred)
    if "roof" in pred and r["raised"]:
        r["roof_pct"]=float(100*abs(pred["roof"]["height_mm"]/item["info"]["truth"][2]-1.))
    return r


def counts_for(rows):
    stats=summarize(rows)
    for g,d in sets(rows):
        errs=[r["roof_pct"] for r in d if "roof_pct" in r]
        s=stats.setdefault(g,{})
        s.update(roof=len(errs),height_pct=np.round(np.percentile(errs,[50,90]),4).tolist() if errs else [],
                 reasons=dict(Counter(t["local"]["prediction"].get("error","solved") for t in d)))
    return stats


def audit(a):
    if a["sources"]!=hashes() or a["desk"]!=PINNED or len(a["rows"])!=360:raise ValueError("invalid metadata")
    for (item,m,p),r in zip(dataset(),a["rows"],strict=True):
        if entry(item,m,r["local"]["prediction"])!=r:raise ValueError("changed results")
    if counts_for(a["rows"])!=a["summary"]:raise ValueError("recount")


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("--check")
    args=cli.parse_args()
    cv2.setNumThreads(1)
    if args.check:
        path=Path(args.check)
        r=json.loads(path.read_bytes())
        audit(r)
    else:
        path=OUT/("roof_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+".json")
        print(path,flush=True)
        hs=hashes()
        rows=[]
        for item,m,p in dataset():
            pred=predict(m,p,item["cam"],raster(item))
            rows.append(entry(item,m,pred))
            if len(rows)%40==0:print(datetime.now(),len(rows),flush=True)
        r=dict(train_only=True,field_verified=False,station_policy_changed=False,sources=hs,desk=PINNED,
               rows=rows,summary=counts_for(rows))
        audit(r)
        save(path,r)
    print("PASS roof trial",path,sha(path))
    for k in ("near_vga","photo","texture","far_vga","carton","white","all"):
        print(k,r["summary"][k])

