"""TRAIN only. Evaluate camera-observed creases independently of the printed labels."""
from quality_bank import *
from desk_trial import hashes as base_hashes,describe
from edge_bundle_v9 import geometry
from crease_support_v9 import candidate
from contest_precision_v9 import check_scale
import argparse

HERE=Path(__file__).resolve()
DESK=OUT/"desk_20261220_181528_585984.json"
PINNED="7d38320ece45a9bea2b53dd6add9fb658b9095b8d47c642a7a5851945cfeed4d"


def hashes():
    p=[HERE,*(ROOT/"software/host_pc"/(f+".py") for f in ("visible_faces_v9","contest_precision_v9","crease_support_v9"))]
    return {**base_hashes(),**{p.relative_to(ROOT).as_posix():sha(p) for p in p}}


def dataset():
    if sha(DESK)!=PINNED:raise ValueError("missing support inputs")
    bank=json.loads(DESK.read_bytes())
    for (item,m),r in zip(observations(),bank["rows"],strict=True):
        if r["input"]!=item["sha256"]:raise ValueError("order")
        yield item,m,r["prediction"]


def trial(data,cam,m,p):
    if "normal" not in p:return dict(error="no_registered_support")
    try:
        _,scene=geometry(dict(m,plane_n=p["normal"],plane_d=p["distance_mm"]),cam)
        q=np.array(p["transport"])
        solve,proof=candidate(data[:2],*data[2:],q,scene,m["desk_noise_px"],p["desk"]["shift_y_px"])
        return dict(q=solve.tolist(),proof=proof)
    except (ValueError,cv2.error,np.linalg.LinAlgError) as e:
        return dict(error=str(e))


def evaluate(item,m,p,report):
    r=row(item,m)
    if "q" in report:
        v=describe(report["q"],item["info"])
        n,b,base,c=geometry(dict(m,plane_n=p["normal"],plane_d=p["distance_mm"]),item["cam"])[1]
        q=report["q"]
        z=(base@q[:2])[2]+n[2]*(q[5]*.5-b)
        screen=check_scale(z,report["proof"]["fit"]["sigma_pct"])
    else:v,screen=dict(solved=False),dict(within=False)
    return dict(r,alg=report,candidate=v,precision=screen)


def summarize(rows):
    s={}
    for name,g in sets(rows):
        k=[dict(t,score=t["candidate"].get("score")) for t in g]
        s[name]=dict(support=counts(k,lambda t:t["candidate"]["solved"]),
                     guarded=counts(k,lambda t:t["precision"]["within"]))
    return s


def run():
    out=[]
    for item,m,p in dataset():
        t=trial(raster(item),item["cam"],m,p)
        out.append(evaluate(item,m,p,t))
        if len(out)%40==0:print(datetime.now(),len(out),flush=True)
    return out


def audit(r):
    if r["sources"]!=hashes() or r["proposal"]!=PINNED or len(r["rows"])!=360:raise ValueError("bad run")
    for (item,m,p),d in zip(dataset(),r["rows"],strict=True):
        if d!=evaluate(item,m,p,d["alg"]):raise ValueError("inconsistent result")
    if r["summary"]!=summarize(r["rows"]):raise ValueError("count mismatch")


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("--check")
    a=cli.parse_args()
    cv2.setNumThreads(1)
    if a.check:
        path=Path(a.check)
        r=json.loads(path.read_bytes())
        audit(r)
    else:
        path=OUT/("crease_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+".json")
        print(path,flush=True)
        hs=hashes()
        rows=run()
        r=dict(train_only=True,field_verified=False,station_policy_changed=False,sources=hs,proposal=PINNED,
               rows=rows,summary=summarize(rows))
        audit(r)
        save(path,r)
    print("PASS crease checks",path,sha(path))
    print(r["summary"]["all"])
