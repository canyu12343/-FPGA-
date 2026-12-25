"""Compare numerical refits on fixed train-only projections. No publication or threshold selection."""
from quality_bank import *
from compare_runtime_fit import score
from edge_bundle_v9 import optical
from test_edge_bundle import test
import argparse

HERE=Path(__file__).resolve()


def hashes():
    p=[HERE,HERE.with_name("test_edge_bundle.py"),ROOT/"software/host_pc/edge_bundle_v9.py"]
    return {**sources(),**{f.relative_to(ROOT).as_posix():sha(f) for f in p}}


def fit(data,cam,m):
    try:
        if not m["valid"] or m["route"]!="observed_strips":return dict(solved=False,error="no_strip_fit")
        q,info=optical(data[:2],cam,m)
        return dict(solved=True,q=q.tolist(),dims=sorted(q[3:5],reverse=True)+[float(q[5])],info=info)
    except (ValueError,np.linalg.LinAlgError,cv2.error) as exc:
        return dict(solved=False,error=str(exc))


def collect():
    rows=[]
    for item,m in observations():
        # Estimator receives only camera intrinsics and current pixel evidence from that scene.
        y=fit(raster(item),item["cam"],m)
        if y["solved"] and item["info"]["raised"]:y["score"]=score(y,item["info"])
        rows.append(dict(row(item,m),local=y))
        if len(rows)%40==0:print(datetime.now(),len(rows),flush=True)
    return rows


def summarize(rows):
    groups={}
    for k,a in sets(rows):
        pos=[v for v in a if v["raised"]]
        paired=[v for v in pos if v["local"]["solved"]]
        good=lambda t:bool(t.get("score") and t["score"]["passed"])
        groups[k]=dict(n=len(pos),solved=len(paired),old=sum(good(t) for t in pos),
                       paired_old=sum(good(t) for t in paired),local=sum(good(t["local"]) for t in paired),
                       gained=sum(not good(t) and good(t["local"]) for t in paired),
                       lost=sum(good(t) and not good(t["local"]) for t in paired),
                       released=sum(t["released"] for t in paired),
                       bad_before=sum(t["released"] and not good(t) for t in paired),
                       bad_after=sum(t["released"] and not good(t["local"]) for t in paired))
    return groups


def audit(bank):
    if bank["sources"]!=hashes() or bank["pins"]!=metadata() or len(bank["rows"])!=360:raise ValueError("changed source")
    for (item,m),r in zip(observations(),bank["rows"]):
        if row(item,m)!={k:v for k,v in r.items() if k!="local"}:raise ValueError("changed proposal")
        y=r["local"]
        if y["solved"]:
            q=y["q"]
            if (sorted(q[3:5],reverse=True)+q[5:]!=y["dims"] or len(q)!=6 or
                y.get("score")!=(score(y,item["info"]) if item["info"]["raised"] else None)):
                raise ValueError("changed geometry")
    if summarize(bank["rows"])!=bank["metrics"]:raise ValueError("recount")


if __name__=="__main__":
    args=argparse.ArgumentParser()
    args.add_argument("--check")
    a=args.parse_args()
    cv2.setNumThreads(1)
    test()
    if a.check:
        p=Path(a.check)
        bank=json.loads(p.read_bytes())
        audit(bank)
    else:
        p=OUT/("local_edge_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+".json")
        print(p,flush=True)
        start=hashes()
        rows=collect()
        bank=dict(train_only=True,field_verified=False,station_policy_changed=False,sources=start,pins=metadata(),
                  rows=rows,metrics=summarize(rows))
        audit(bank)
        save(p,bank)
    print("PASS local edge trial",p,sha(p))
    for k in ("near_vga","photo","texture","far_vga","carton","white","all"):print(k,*bank["metrics"][k].values())
