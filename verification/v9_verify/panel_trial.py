"""TRAIN only. Independent panel reconstruction from the two masks and the supporting plane."""
from quality_bank import *
from tangent_trial import hashes as base,entry,stats
from edge_bundle_v9 import geometry
from panel_pose_v9 import fit
from crease_support_v9 import check_seams,roof_evidence
from metrology_v9 import support_after_update
from contest_precision_v9 import check_scale
import argparse
HERE=Path(__file__).resolve()
INPUT=OUT/"tangent_20261220_184031_117655.json"
DIGEST="8ea219e823759f61e88e8d8df583ee86fc56e04b29b4ea2bc19b16b923d56aba"


def hashes():
    files=[HERE,HERE.with_name("test_panel_pose.py"),
           *(ROOT/"software/host_pc"/(p+".py") for p in ("panel_pose_v9","visible_faces_v9","crease_support_v9","contest_precision_v9"))]
    return {**base(),**{f.relative_to(ROOT).as_posix():sha(f) for f in files}}


def paired():
    if sha(INPUT)!=DIGEST:raise ValueError("changed tangent poses")
    bank=json.loads(INPUT.read_bytes())
    if bank["sources"]!=base():raise ValueError("source change")
    for (item,m),r in zip(observations(),bank["rows"],strict=True):
        if item["sha256"]!=r["input"]:raise ValueError("input mismatch")
        yield item,m,r["local"]["prediction"]


def scene(t,cam):
    q=t["q"]
    m=dict(plane_n=t["normal"],plane_d=t["distance"],center_table_mm=q[:2],yaw_rad=q[2],dims_xy_mm=q[3:5],H_mm=q[5])
    return geometry(m,cam)


def solve(arrays,cam,t):
    if "q" not in t:return dict(error=t["error"])
    images=arrays[:2]
    raw,conf=arrays[2:]
    z,params=scene(t,cam)
    dy=t["data"]["support"]["shift_y_px"]
    sd=t["data"]["noise"]
    try:q,proof=fit(images,z,params,dy)
    except (np.linalg.LinAlgError,cv2.error,ValueError) as exc:return dict(error=str(exc))
    result=dict(q=q.tolist(),proof=proof)
    try:
        checked=support_after_update(q,*params,raw,6,conf,sd)
        result["observed"]=checked
        pair=[check_seams(im,q,params,e,proof["blur"],dy) for e,im in enumerate(images)]
        result["creases"]=pair
        result["shared"]=sorted(set(pair[0])&set(pair[1]))
        result["roof"]=roof_evidence(raw,conf,q,params,sd)
        result["stress"]=check_scale(checked["depth_mm"],proof["sigma_pct"])
    except (np.linalg.LinAlgError,cv2.error,ValueError) as e:result["reject"]=str(e)
    return result


def metrics(rows):
    out=stats(rows)
    for group,data in sets(rows):
        def witness(t):
            a=t["local"]["prediction"]
            return bool(a.get("roof") and len(a.get("shared",[]))>=2 and a["stress"]["within"] and min(a["proof"]["gains"])>0)
        out[group]["diagnostic_only"]=counts([dict(t,score=t["local"].get("score")) for t in data],witness)
    return out


def audit(bank):
    if bank["sources"]!=hashes() or bank["input"]!=DIGEST or len(bank["rows"])!=360:raise ValueError("bad receipt")
    for (item,m,t),r in zip(paired(),bank["rows"],strict=True):
        if entry(item,m,r["local"]["prediction"])!=r:raise ValueError("inconsistent prediction")
    if metrics(bank["rows"])!=bank["summary"]:raise ValueError("recount")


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
        path=OUT/("panel_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+".json")
        print(path,flush=True)
        hs=hashes()
        rows=[]
        for item,m,t in paired():
            pred=solve(raster(item),item["cam"],t)
            rows.append(entry(item,m,pred))
            if len(rows)%40==0:print(datetime.now(),len(rows),flush=True)
        bank=dict(train_only=True,field_verified=False,station_policy_changed=False,
                  sources=hs,input=DIGEST,rows=rows,summary=metrics(rows))
        audit(bank)
        save(path,bank)
    print("PASS panel trial",path,sha(path))
    for k in ("near_vga","photo","texture","far_vga","carton","white","all"):
        print(k,bank["summary"][k])

