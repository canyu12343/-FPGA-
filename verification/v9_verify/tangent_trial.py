"""TRAIN only, bootstrap pose without a prior on height or camera roll."""
from quality_bank import *
from desk_trial import describe
from tangent_cuboid_v9 import initialize
from edge_trial import summarize
from collections import Counter
import argparse
HERE=Path(__file__).resolve()


def hashes():
    files=[HERE,HERE.with_name("test_tangent_cuboid.py"),HERE.with_name("desk_trial.py"),HERE.with_name("edge_trial.py"),
           *(ROOT/"software/host_pc"/(p+".py") for p in ("tangent_cuboid_v9","desk_registration_v9","edge_bundle_v9"))]
    return {**sources(),**{f.relative_to(ROOT).as_posix():sha(f) for f in files}}


def infer(data,cam,plane):
    try:
        q,s,meta=initialize(data[:2],*data[2:],cam,plane)
        return dict(q=q.tolist(),normal=s[0].tolist(),distance=float(s[1]),data=meta)
    except (ValueError,cv2.error,np.linalg.LinAlgError) as err:return dict(error=str(err))


def estimate(item,m):
    # Input is the measured support alone. No seed, prior height or primary extent.
    plane=(m["plane_n"],m["plane_d"],m["desk_noise_px"]) if m.get("valid") else None
    return infer(raster(item),item["cam"],plane)


def entry(item,m,pred):
    return dict(row(item,m),local=dict(describe(pred.get("q"),item["info"]),prediction=pred))


def stats(rows):
    out=summarize(rows)
    for g,data in sets(rows):
        out[g]["errors"]=dict(Counter(t["local"]["prediction"].get("error","solved") for t in data))
        errors=[t["local"]["score"]["pct"] for t in data if t["local"].get("score")]
        out[g]["median"]=np.round(np.median(errors,axis=0),4).tolist() if errors else None
    return out


def audit(r):
    if r["sources"]!=hashes() or r["pins"]!=metadata() or len(r["rows"])!=360:raise ValueError("invalid inputs")
    for (item,m),v in zip(observations(),r["rows"],strict=True):
        if entry(item,m,v["local"]["prediction"])!=v:raise ValueError("changed measurement")
    if stats(r["rows"])!=r["summary"]:raise ValueError("changed counts")


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--check")
    a=parser.parse_args()
    cv2.setNumThreads(1)
    if a.check:
        path=Path(a.check)
        result=json.loads(path.read_bytes())
        audit(result)
    else:
        path=OUT/("tangent_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+".json")
        print(path,flush=True)
        hs=hashes()
        rows=[]
        for item,m in observations():
            rows.append(entry(item,m,estimate(item,m)))
            if len(rows)%40==0:print(datetime.now(),len(rows),flush=True)
        result=dict(sources=hs,pins=metadata(),train_only=True,field_verified=False,station_policy_changed=False,
                    rows=rows,summary=stats(rows))
        audit(result)
        save(path,result)
    print("PASS tangent trial",path,sha(path))
    for k in ("near_vga","photo","texture","far_vga","carton","white","all"):
        print(k,result["summary"][k])

