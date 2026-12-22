"""Isolate line fit and depth rejections on development sequences only.

No reference image, annotation, known face size or distance in predict().
An unconfirmed hypothesis is kept for diagnostics only and cannot be
counted as a reported object. The deployed code has additional vetoes.
"""
import numpy as np
from cold_replay import (acquire,intake,versions,SIZE,plan,restore,sha,store,get,Path,
                     cv2,m,time,argparse,require,env,fit,pins)
from geometry_v11 import line_fit as line


def stamp():
    files=(Path(__file__),Path(line.__file__),Path(line.native.__file__),
           line.native.SOURCE,line.native.MODULE)
    return dict(pins(),**{p.name:sha(p) for p in files})


def inspect_fit(data,cam):
    a=time.perf_counter()
    trial={}
    try:
        scene,noise,q,desk=fit.initialize(data,cam)
        dy=desk["shift_y_px"]
        b=time.perf_counter()
        trial.update(initial_ms=(b-a)*1.e3,table=env.seed.scene_dict(scene),sigma=noise,dy=dy)
        v,details=line.solve(data[:2],scene,q,dy)
        box=env.reference.box(v,scene,cam)
        trial.update(fit_ms=(time.perf_counter()-b)*1.e3,fit=v.tolist(),stats=details,
                    initial=q.tolist())
        result=env.prove(data,cam,box,scene,noise,dy)
    except m.NUMERIC as exc:
        result=dict(reason=str(exc))
    trial.update(ms=(time.perf_counter()-a)*1.e3)
    if "fit" in trial and not result.get("box"):
        for label,check in (("depth",lambda:env.table_native.witness(box,data,cam)),
                            ("cells",lambda:env.bench_witness.evidence(box,data,scene,noise)),
                            ("texture",lambda:env.bench_optics.optical(data,box,scene,noise,dy))):
            try:trial[label]=check()
            except m.NUMERIC as exc:trial[label]=str(exc)
        try:
            x,y,h,model,lo,hi=env.bench_witness.samples(box,data,scene)
            trial.update(rays=len(h),extent=(hi-lo).tolist(),observed=np.percentile(h,[10,50,90]).tolist(),
                          expected=np.percentile(model,[10,50,90]).tolist(),
                          mismatch=np.percentile(abs(h-model),[10,50,90]).tolist())
        except m.NUMERIC:pass
    return dict(result,ms=trial["ms"]),trial


def path(root,tag):
    require(tag.isalnum(),"tag")
    return root/("line_diag_"+tag+".json")


def run(series,tag):
    require(env.table_native.attach() and line.area.attach() and line.native.attach(),"build kernels")
    cv2.setNumThreads(1)
    locked=stamp()
    root,geom,proof=acquire(series)
    dest=path(root,tag)
    require(not dest.exists(),"already exists")
    seen=[];output=[]
    for k in range(SIZE[series]):
        streams=intake(root,proof,k,series)
        seen.append(versions(streams))
        for _,pairs in plan(series,k):
            for i,j in pairs:
                f=restore(root/("group_%02d"%i),streams[i][0][j],geom)
                geom.identity(f)
                r,t=inspect_fit(m.planes(f),m.camera(geom))
                output.append(dict(group=i,index=j,frame=m.identity(f),line=r,diag=t))
    require(locked==stamp(),"changed solver")
    print("sealed development",series,store(dest,dict(code=locked,inputs=seen,
                    physical=False,development=True,rows=output),True),flush=True)


def score(series,tag):
    from parcel_score import projected_target,inspect,check_id,table
    root,geom,proof=acquire(series)
    dest=path(root,tag)
    result=get(dest)
    require(result["code"]==stamp() and result["development"] and not result["physical"],"drift")
    rows=[];expected=[]
    for k in range(SIZE[series]):
        streams=intake(root,proof,k,series)
        require(result["inputs"][k]==versions(streams),"different packets")
        for _,pairs in plan(series,k):
            for i,j in pairs:expected.append((i,j,streams[i][0][j]))
    for (i,j,ref),r in zip(expected,result["rows"],strict=True):
        require((i,j)==(r["group"],r["index"]),"different exposure")
        check_id(r["frame"],ref)
        truth=projected_target(series,i,j,proof["camera"])
        v=r["line"]
        if v.get("box"):
            require(v["engine"]==env.TAG and not v["accuracy_verified"] and
                    not v["inherited_dimensions"] and v["depth_proof"]["cells"]>=4 and
                    (env.bench_witness if v["decision"]=="q6" else env.bench_optics).accept(v["relief"]),
                    "missing proof")
        observed=(inspect(v,*truth) if truth else dict(returned=bool(v.get("box")),
                  reason=v["reason"],ms=v["ms"]))
        rows.append(dict(group=i,index=j,z=truth[1] if truth else 0,positive=bool(truth),line=observed))
    report=table(rows,series)
    print("scored development",series,store(root/("line_score_"+tag+".json"),
        dict(report=report,rows=rows,development=True,physical=False,inputs=sha(dest)),True),flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("action",choices=("predict","score"))
    p.add_argument("series",choices=(*SIZE,"all"))
    p.add_argument("tag")
    a=p.parse_args()
    for s in SIZE if a.series=="all" else (a.series,):
        (run if a.action=="predict" else score)(s,a.tag)
