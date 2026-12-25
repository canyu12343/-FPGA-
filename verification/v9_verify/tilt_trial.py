"""Pose independent of the label. Pixel-observed final cuboid is evaluated after inference."""
from quality_bank import *
from panel_trial import paired,scene,entry,stats,hashes as primary
from facet_tilt_v9 import refine
from face_witness_v9 import parallax,oriented_roof
from crease_support_v9 import check_seams
from contest_precision_v9 import budget,FACTOR
from metrology_v9 import support_after_update
import argparse
HERE=Path(__file__).resolve()
INPUT=OUT/"panel_20261220_184300_076717.json"
PIN="a22edc40732c71b11cfe28ebf65103df042a58379fcb894fc8e40fb1e904d5ea"


def hashes():
    files=[HERE,HERE.with_name("test_facet_tilt.py"),*(ROOT/"software/host_pc"/(p+".py") for p in ("facet_tilt_v9","face_witness_v9"))]
    return {**primary(),**{f.relative_to(ROOT).as_posix():sha(f) for f in files}}


def proposals():
    if sha(INPUT)!=PIN:raise ValueError("unsupported input")
    r=json.loads(INPUT.read_bytes())
    if r["sources"]!=primary():raise ValueError("input source")
    for (item,m,t),s in zip(paired(),r["rows"],strict=True):
        if item["sha256"]!=s["input"]:raise ValueError("wrong frame")
        yield item,m,t,s["local"]["prediction"]


def predict(f,g,a,cam):
    if "q" not in a:return dict(error=a["error"])
    q=np.asarray(a["q"])
    _,s=scene(g,cam)
    k=g["data"]
    desk=k["support"]
    dy=desk["shift_y_px"]
    sd=k["noise"]
    try:
        updated,new,info=refine(f[:2],q,s,desk,a["proof"])
        y=dict(q=updated.tolist(),normal=new[0].tolist(),distance_mm=float(new[1]),fit=info)
    except (np.linalg.LinAlgError,cv2.error,ValueError) as e:return dict(error=str(e))
    try:
        y["observed"]=support_after_update(updated,*new,f[2],6,f[3],sd)
        checks=[check_seams(im,updated,new,e,info["blur"],dy) for e,im in enumerate(f[:2])]
        y["parallax"]=parallax(updated,new,dy,checks)
        roof=oriented_roof(*f[2:],updated,new,sd)
        y["roof"]=roof
        z=roof["median_mm"]
        uncertainty=100*desk["sigma_px"]*z/(cam["fx"]*cam["baseline_mm"])
        stress=FACTOR*np.hypot(info["conditional_sigma_pct"],np.array([1,1,1,3])*uncertainty)
        y["stress"]=stress.tolist()
        if max(stress)>=budget(z) or min(a["proof"]["gains"])<=0:raise ValueError("sensitive_to_edges")
    except (np.linalg.LinAlgError,cv2.error,ValueError) as e:y["reject"]=str(e)
    return y


def metrics(rows):
    out=stats(rows)
    for name,entries in sets(rows):
        def accepted(r):
            a=r["local"]["prediction"]
            return "q" in a and "roof" in a and not a.get("reject")
        out[name]["observed"]=counts([dict(r,score=r["local"].get("score")) for r in entries],accepted)
    return out


def audit(bank):
    if bank["sources"]!=hashes() or bank["input"]!=PIN or len(bank["rows"])!=360:raise ValueError("wrong inputs")
    for (item,m,t,a),r in zip(proposals(),bank["rows"],strict=True):
        if r!=entry(item,m,r["local"]["prediction"]):raise ValueError("changed results")
    if metrics(bank["rows"])!=bank["summary"]:raise ValueError("summary changed")


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("--check")
    a=cli.parse_args()
    cv2.setNumThreads(1)
    if a.check:
        path=Path(a.check)
        bank=json.loads(path.read_bytes())
        audit(bank)
    else:
        path=OUT/("tilt_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+".json")
        print(path,flush=True)
        hs=hashes()
        rows=[]
        for item,m,t,d in proposals():
            pred=predict(raster(item),t,d,item["cam"]) if "q" in d else dict(error=d["error"])
            rows.append(entry(item,m,pred))
            if len(rows)%40==0:print(datetime.now(),len(rows),flush=True)
        bank=dict(train_only=True,field_verified=False,station_policy_changed=False,
                  sources=hs,input=PIN,rows=rows,summary=metrics(rows))
        audit(bank)
        save(path,bank)
    print("PASS tilt refit",path,sha(path))
    for k in ("white","all"):print(k,bank["summary"][k])

