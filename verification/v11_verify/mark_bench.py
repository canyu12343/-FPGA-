"""Sealed comparison with development *predictions*. No XYZ truth assumed."""
from collections import Counter
from pathlib import Path
import re, sys, time
from dev_pixels import np, cv2, get, sha, store, require, stamp
import development_bench as db
import floor_probe as fp
from geometry_v11.quality import floor_mark as mark


def versions():
    return db.versions([Path(__file__),Path(mark.__file__),*fp.sources()])


def verify(raw,cam,rec):
    require(rec["accepted"]==(rec["point"] is not None),"invalid location state")
    if not rec["accepted"]:
        require("reason" in rec,"silent rejection")
        return
    p=rec["point"]
    x,y=p["uv"]
    sample=raw[p["frame_index"]][y,x]
    code=int(sample["disp_q"])
    d=code/64.
    require(code==p["q6"] and p["frame_index"]==7 and int(sample["conf"])&210==194 and
            min(p["half_counts"])>0 and not p["measured_center"],"unwitnessed point")
    xyz=np.array(p["xyz_mm"])
    expected=xyz[:2]/xyz[2]*[cam["fx"],cam["fy"]]+[cam["cx"],cam["cy"]]
    need=cam["fx"]*cam["baseline_mm"]/xyz[2]+cam["d_cx"]
    require(abs(need-d)<1.e-7 and np.max(abs(expected-p["uv"]))<1.e-7 and
            np.max(abs(expected-[d,0]-p["right"]))<1.e-7,"point does not close")


def predict():
    v=versions()
    rows={}
    start=time.monotonic()
    for key,raw,cam,bank,prior in fp.inputs():
        tic=time.monotonic()
        rec=mark.observe(raw,cam,bank,prior["floor"])
        ms=1000.*(time.monotonic()-tic)
        verify(raw,cam,rec)
        require(key not in rows,"duplicate key")
        rows[key]=dict(rec,sensor_sha256=prior["sensor_sha256"],ms=ms)
        if len(rows)%5==0:
            print(len(rows),round(time.monotonic()-start,1),sum(x["accepted"] for x in rows.values()),
                  flush=True)
    require(len(rows)==27 and v==versions(),"changed set")
    target=db.path("ground_mark_"+stamp()+".json")
    raw=dict(source=v,rows=rows,development_only=True,blind_opened=False,accuracy_verified=False)
    sig=store(target,raw)
    store(db.path(target.stem+".seal.json"),dict(sha256=sig))
    print(target.name,sig,flush=True)
    return target.name


def signed_distance(poly,p):
    return float(cv2.pointPolygonTest(cv2.convexHull(np.asarray(poly,"f")),tuple(map(float,p)),True))


def compare(p,box):
    if "dims" not in box:return dict(available=False)
    interior=[signed_distance(box[k],p[u]) for k,u in (("left","uv"),("right","right"))]
    c=np.asarray(box["corners"])
    axes=c[[1,2,4]]-c[0]
    extent=np.linalg.norm(axes,axis=1)
    pos=(axes@(np.array(p["xyz_mm"])-c[0]))/extent
    delta=np.minimum(pos,extent-pos)
    normal=max(0.,float(delta.min())) if min(delta)>=0 else float(np.linalg.norm(delta.clip(max=0.)))
    return dict(available=True,inside=bool(min(interior)>=0.),margin_px=interior,
                nearest_boundary_mm=normal)


def score(name,reference):
    from joint_score import sealed
    require(re.fullmatch(r"ground_mark_\d{8}_\d{6}_\d{6}.json",name) and
            re.fullmatch(r"registered_fit_\d{8}_\d{6}_\d{6}.json",reference),"run id")
    def read(t):
        path=db.path(t)
        h=sha(path)
        require(h==get(db.path(path.stem+".seal.json"))["sha256"],"bad seal")
        r=get(path)
        require(r["development_only"] and not r["blind_opened"] and not r["accuracy_verified"],
                "non-development input")
        return h,r
    sig,results=read(name)
    require(results["source"]==versions(),"version drift")
    refsha,ref=read(reference)
    initial,early,table,_,empty,_=sealed(db.JOINT_PRED)
    rows={}
    require(set(results["rows"])==set(initial)==set(ref["rows"]),"roster")
    for key,row in results["rows"].items():
        require(initial[key]["sensor_sha256"]==row["sensor_sha256"]==
                ref["rows"][key]["sensor_sha256"],"changed scene")
        role="empty" if key in empty else "early" if key in early else "measured"
        tier=0 if role=="empty" else int(early[key]["key"][0] if role=="early" else
                                        table[key]["dist_tier_mm"])
        comparison=compare(row["point"],ref["rows"][key]["review"]) if row["accepted"] else {}
        rows[key]=dict(role=role,tier=tier,found=row["accepted"],registered=row["registered"],
                       reason=row.get("reason","ok"),**comparison)
    for role in ("measured","early","empty"):
        group=[r for r in rows.values() if r["role"]==role]
        both=[r for r in group if r.get("available")]
        print(role,len(group),sum(x["registered"] for x in group),sum(x["found"] for x in group),
              len(both),sum(x["inside"] for x in both),Counter(x["reason"] for x in group))
        if both:
            print("two-eye min margin px",
                np.round(np.percentile([min(x["margin_px"]) for x in both],[0,50]),2),
                "proxy nearest mm",np.round(np.percentile([x["nearest_boundary_mm"]
                   for x in both],[50,95]),2))
    stats=dict(source=sig,reference=refsha,rows=rows,physical_accuracy_verified=False)
    out=db.path("ground_mark_comparison_"+stamp()+".json")
    print(out.name,store(out,stats))


if __name__=="__main__":
    require(len(sys.argv) in (2,3),"reference fit required")
    score(sys.argv[2] if len(sys.argv)==3 else predict(),sys.argv[1])
