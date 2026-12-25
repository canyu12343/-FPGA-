"""Exhaustive pairing *before* reading any identities. No live application.

Two initial detections do not prove that the item is the same. Challenging
every available pair includes repetitions and deliberate identity mismatches.
"""
import argparse
from itertools import combinations
from pathlib import Path
import re
import development_bench as db
from dev_pixels import np,cv2,get,store,require,stamp,sha
from geometry_v11.quality import bundle_views as views
from geometry_v11 import measure
from geometry_v11.optics import native
from upright_compare import files


def version():
    return db.versions(files()+[Path(views.__file__),Path(__file__)])


def compare(a,b):
    different = 180./np.pi*np.arccos(np.clip(abs(
        a.pose.axes[a.order[0]]@b.pose.axes[b.order[0]]),0.,1.))
    start = np.stack([s.lengths(s.pose) for s in (a,b)])
    pair = dict(angle_deg=float(different),average=start.mean(0).tolist(),valid=False)
    # A loose compatibility screen with an image-scale allowance.
    resolution = np.hypot(a.pose.displacement(),b.pose.displacement())
    tolerance = np.hypot(.15*start.min(0),3.*resolution)
    if np.any(np.ptp(start,axis=0)>tolerance):
        return dict(pair,reason="incompatible_observations")
    try:
        results = views.solve([a,b])
        for (model,meta),s in zip(results,(a,b)):
            db.check(model,s.pose.cam)
        require(np.allclose(results[0][0]["dims"],results[1][0]["dims"]),"shape mismatch")
        # Record all converged models. This stricter screen is a diagnostic,
        # not an identity test. It uses both cameras of both observations.
        consistent = all(m["move"]<=5. and m["after"][0]<.85 and m["after"][1]<.25
                         for v,m in results)
        return dict(pair,solution=results,valid=bool(consistent))
    except measure.NUMERIC as exc:
        return dict(pair,reason=str(exc))


def predict():
    cv2.setNumThreads(1)
    lock = version()
    f = db.path(db.JOINT_PRED)
    require(sha(f)==db.JOINT_SHA,"base seal")
    base = get(f)
    require(base["development_only"] and not base["blind_opened"] and base["source"]==db.jp.versions(),
            "outside development evidence")
    packets,ids,observed={},{},{}
    for key,frames,cam,_ in db.jp.roster():
        prior = base["rows"][key]
        digest = db.jp.previous.first.data_hash(frames)
        require(digest==prior["sensor_sha256"] and key not in ids,"raw identity")
        ids[key]=digest
        p=prior["unassisted"]
        db.check(p,cam)
        if "dims" not in p:
            continue
        observed[key]=p["dims"]
        floor=prior["floor"]
        ev=native.Evidence(frames)
        chart=native.Chart((floor["normal"],floor["height_mm"]),cam)
        packets[key]=views.Snapshot.observe(chart,ev.eyes,*ev.observed,p)
        require(db.jp.previous.first.data_hash(frames)==digest,"pixel change")
    output=[]
    for i,j in combinations(sorted(ids),2):
        item=compare(packets[i],packets[j]) if i in packets and j in packets else (
            dict(reason="one_or_both_missing",valid=False))
        output.append(dict(i=i,j=j,**item))
    require(set(ids)==set(base["rows"]) and version()==lock,"session drift")
    out=db.path("two_views_fit_"+stamp()+".json")
    digest=store(out,dict(source=lock,rows=output,hashes=ids,visible=observed,development_only=True,
                          accuracy_verified=False,blind_opened=False))
    store(out.with_suffix(".seal.json"),dict(sha256=digest,count=len(output)))
    print(out.name,digest,len(packets),len(output))


def score(name):
    from joint_score import sealed,lab
    require(re.fullmatch(r"two_views_fit_\d{8}_\d{6}_\d{6}\.json",name),"version")
    path=db.path(name)
    proof=get(path.with_suffix(".seal.json"))
    require(proof["sha256"]==sha(path),"pair seal")
    data=get(path)
    require(data["source"]==version() and data["development_only"] and
            not data["blind_opened"] and not data["accuracy_verified"],"prediction source")
    initial,early,table,sizes,empty,origin=sealed(db.JOINT_PRED)
    require({k:v["sensor_sha256"] for k,v in initial.items()}==data["hashes"],"sensor seal")
    pairs=list(combinations(sorted(initial),2))
    require(proof["count"]==len(pairs) and [(v["i"],v["j"]) for v in data["rows"]]==pairs,"pair loss")
    def obj(k):
        return early[k]["key"][1] if k in early else table[k]["box_id"]
    def dimensions(k):
        if k in early:
            return np.asarray(sizes[obj(k)])
        return np.asarray(lab.score_item(table[k],initial[k]["unassisted"])["truth"][:3])
    def errors(d,correct):
        ratio=np.asarray(d)/correct
        return (100.*abs(np.r_[ratio,np.prod(ratio)]-1.)).tolist()
    result=[]
    for row in data["rows"]:
        i,j=row["i"],row["j"]
        kind="empty" if i in empty or j in empty else "same" if obj(i)==obj(j) else "other"
        item=dict(kind=kind,both="average" in row,fit="solution" in row,valid=row["valid"],
                  separated=row.get("angle_deg",0.)>=50.)
        if kind=="same" and item["fit"]:
            actual=dimensions(i)
            require(np.allclose(actual,dimensions(j)),"unresolved repeated-item dimensions")
            item.update(single=[errors(data["visible"][k],actual) for k in (i,j)],
                        average=errors(row["average"],actual),joint=errors(row["solution"][0][0]["dims"],actual))
        result.append(item)
    groups={}
    for kind in ("same","other","empty"):
        subset=[x for x in result if x["kind"]==kind]
        groups[kind]=[len(subset)]+[sum(v[k] for v in subset) for k in ("both","fit","valid")]
    print("total / two shapes / solved / consistent",groups)
    summary={}
    for name,sel in (("converged","fit"),("consistent","valid"),("different_angle","separated")):
        items=[v for v in result if v["kind"]=="same" and v["fit"] and v[sel]]
        summary[name]=dict(n=len(items))
        if not items:continue
        for k in ("single","average","joint"):
            mat=np.asarray([v[k] for v in items]).reshape(-1,4)
            summary[name][k]=dict(median=np.median(mat,0).tolist(),mean=mat.mean(0).tolist())
            print(name,len(items),k,np.round(np.median(mat,0),2),np.round(mat.mean(0),2))
    target=db.path("two_views_comparison_"+stamp()+".json")
    print(target.name,store(target,dict(base=origin,source=proof,groups=groups,summary=summary,rows=result,
                                       development_only=True,blind_opened=False)))


if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("--score")
    args=ap.parse_args()
    score(args.score) if args.score else predict()
