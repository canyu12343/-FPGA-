"""All combinations of stationary observations, including different objects.

No physical ID is consulted until the prediction list (including all empty
and incompatible inputs) is committed. Identities are score labels only.
"""
from itertools import combinations
from pathlib import Path
import argparse
import re
import development_bench as db
from dev_pixels import cv2,np,sha,require,get,store,stamp
from geometry_v11.quality import scan_blocks as scan
from geometry_v11 import measure
from geometry_v11.optics import native
import static_review_score

ESTIMATES=("curvature","cluster")


def version():
    return db.versions([Path(__file__),Path(scan.__file__),*static_review_score.files()])


def proof():
    # Symmetric camera sensitivity, a strongly tilted nuisance plane and
    # a second view at twice the stereo range.
    cam=dict(fx=608.,fy=608.,cx=319.,cy=239.,d_cx=0.,baseline_mm=30.)
    base=np.array([240.,110.,140.])
    axes=np.array([[0.,-1.,0.],[1.,0.,0.],[0.,0.,1.]])
    def create(sides,z,k):
        order=np.array([1,2,0])
        q=scan.pg.Pose(np.array([0.,0.,z]),axes,sides[[2,0,1]],cam)
        jac=np.zeros((9,3))
        jac[3:6,:]=np.eye(3)
        return scan.View(q,order,"shape",z/608.,np.diag(k),jac)
    a=create(base,610.,[1,1,3])
    b=create(base*[1.01,.99,1.02],1220.,[4,4,1])
    out=scan.common([a,b])
    target=base*np.array([1.01**.2,.99**.2,1.02**.75])
    require(all(np.allclose(r["dims"],target) for r in out),"precision fusion")
    reverse=scan.common([b,a])
    require(np.allclose(reverse[1]["corners"],out[0]["corners"]),"order")
    for group in ([a],[a,create(base*2.,1200.,[3,3,3])]):
        try:scan.common(group)
        except measure.NUMERIC:continue
        raise AssertionError("missing or contradictory view accepted")
    print("PASS profile elimination, view order and disagreement",flush=True)


def predict():
    cv2.setNumThreads(1)
    native.connect()
    pre=version()
    require(sha(db.path(db.JOINT_PRED))==db.JOINT_SHA,"missing reference")
    base=get(db.path(db.JOINT_PRED))
    require(base["development_only"] and not base["blind_opened"] and
            base["source"]==db.jp.versions(),"roster or source")
    views,ids,models={},{},{}
    for key,frames,cam,_ in db.jp.roster():
        prior=base["rows"][key]
        digest=db.jp.previous.first.data_hash(frames)
        require(digest==prior["sensor_sha256"] and key not in ids,"duplicate input")
        ids[key]=digest
        if "dims" not in prior["unassisted"]:continue
        try:
            src,pose=scan.inspect(frames,cam,prior["floor"],prior["unassisted"])
            views[key]=[scan.View.make(src,pose,spread=b) for b in (False,True)]
        except measure.NUMERIC:
            continue
        require(db.jp.previous.first.data_hash(frames)==digest,"input changed")
        models[key]=views[key][0].size.tolist()
    require(len(ids)==27 and set(ids)==set(base["rows"]) and len(set(ids.values()))==27,
            "missing or duplicated burst")
    print("observations",len(models),flush=True)
    out=[]
    for length in (2,3):
        for keys in combinations(sorted(ids),length):
            entry=dict(keys=keys)
            if all(k in views for k in keys):
                mat=np.stack([models[k] for k in keys])
                entry.update(mean=mat.mean(0).tolist(),median=np.median(mat,axis=0).tolist())
                for column,name in enumerate(ESTIMATES):
                    seq=[views[k][column] for k in keys]
                    try:
                        result=scan.common(seq)
                        for v,model in zip(seq,result,strict=True):db.check(model,v.pose.cam)
                    except measure.NUMERIC as exc:
                        entry[name]=dict(reason=str(exc)[:68])
                        continue
                    entry[name]=dict(dims=result[0]["dims"],worst=max(v["shift"] for v in result))
            out.append(entry)
    require(len(out)==3276 and version()==pre,"incomplete")
    f=db.path("scan_fit_"+stamp()+".json")
    proof=store(f,dict(development_only=True,blind_opened=False,accuracy_verified=False,
                       hashes=ids,models=models,source=pre,entries=out))
    store(f.with_suffix(".seal.json"),dict(sha256=proof,count=len(out)))
    print(f.name,proof,flush=True)
    return f.name


def score(name):
    from joint_score import sealed,lab
    require(re.fullmatch(r"scan_fit_\d{8}_\d{6}_\d{6}\.json",name),"file")
    f=db.path(name)
    lock=get(f.with_suffix(".seal.json"))
    require(lock["sha256"]==sha(f),"changed predictions")
    record=get(f)
    require(record["source"]==version() and record["development_only"] and
            not record["blind_opened"] and not record["accuracy_verified"],"source")
    initial,early,table,sizes,empty,origin=sealed(db.JOINT_PRED)
    require({k:v["sensor_sha256"] for k,v in initial.items()}==record["hashes"],"inputs")
    keys=[list(t) for n in (2,3) for t in combinations(sorted(initial),n)]
    require(lock["count"]==len(keys) and [r["keys"] for r in record["entries"]]==keys,"combinations")
    def obj(k):return early[k]["key"][1] if k in early else table[k]["box_id"]
    def truth(k):
        if k in early:return np.asarray(sizes[obj(k)])
        return np.asarray(lab.score_item(table[k],initial[k]["unassisted"])["truth"][:3])
    def error(x,target):
        a=np.asarray(x)/target
        return np.abs(100.*(np.r_[a,np.prod(a)]-1.)).tolist()
    summary=[]
    for n in (2,3):
        for name in ESTIMATES:
            nums={"same":[0,0,0],"other":[0,0,0],"empty":[0,0,0]}
            err=[]
            for r in record["entries"]:
                sel=r["keys"]
                if len(sel)!=n:continue
                group="empty" if set(sel)&set(empty) else "same" if len(set(map(obj,sel)))==1 else "other"
                nums[group][0]+=1
                if "mean" not in r:continue
                nums[group][1]+=1
                if "dims" not in r[name]:continue
                nums[group][2]+=1
                if group=="same":
                    target=truth(sel[0])
                    require(all(np.allclose(truth(k),target) for k in sel),"truth")
                    err.append({s:error(x,target) for s,x in
                                (("est",r[name]["dims"]),("mean",r["mean"]),("median",r["median"]))})
            print(n,name,nums)
            d=dict(length=n,method=name,counts=nums)
            for key in ("mean","median","est"):
                if not err:continue
                a=np.asarray([e[key] for e in err])
                median,p90=np.percentile(a,[50,90],axis=0)
                count=[int((a[:,:3].max(1)<q).sum()) for q in (1.,2.,3.)]
                print(key,np.round(median,2),np.round(p90,2),count)
                d[key]=dict(median=median.tolist(),p90=p90.tolist(),below=count)
            summary.append(d)
    target=db.path("scan_comparison_"+stamp()+".json")
    print(target.name,store(target,dict(summary=summary,source=origin,prior=sha(f),
                                        development_only=True,blind_opened=False,accuracy_verified=False)))


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("--self-test",action="store_true")
    cli.add_argument("--score")
    opt=cli.parse_args()
    proof()
    if not opt.self_test:score(opt.score or predict())
