"""Measure the disagreement of scene edges with E97 optical fits, after sealing the baseline."""
import argparse
import re
from pathlib import Path
from collections import Counter
from dev_pixels import require, sha, store, stamp, cv2, get, np
from motion_outline import OUT, native, measure
from geometry_v11.joint import edge_spread, profile_refit
from geometry_v11 import panels
from studio_archive import bursts, session, EARLY, SESSION
from field_predict import data_hash
import review_history


def sources():
    return {p.name:sha(p) for p in (Path(__file__),Path(profile_refit.__file__),Path(edge_spread.__file__),
       Path(profile_refit.current.__file__),Path(native.__file__),Path(review_history.__file__))}


def density(item,last,cam):
    # Count only pixels strictly inside the *continuous* projected solid.
    # Intersect calibrated rays with all six slabs, with no use of Q for
    # determining membership. Bin by distance to the projected silhouette.
    v=np.asarray(item["corners"],float)
    poly=cv2.convexHull(np.array(item["left"],"f")).reshape(-1,2)
    a=poly
    d=np.roll(poly,-1,axis=0)-a
    n=d[:,[1,0]]*[-1,1]/np.linalg.norm(d,axis=1)[:,None]
    y,x=np.mgrid[0:last.shape[0],0:last.shape[1]].reshape(2,-1)
    t=np.column_stack((x,y))@n.T-(n*a).sum(1)
    margin=t.min(1)
    take=margin>0.
    uv=np.column_stack((x[take],y[take]))
    rays=panels.rays(uv,cam)
    axes,_=profile_refit.lines.basis(v)
    origin=v@axes.T
    lo,hi=origin.min(0),origin.max(0)
    entry=np.where(lo>0.,lo,np.where(hi<0.,hi,0.))
    visible=entry!=0.
    q0=(rays@(axes[visible]/entry[visible,None]).T).min(1)*cam["fx"]*cam["baseline_mm"]+cam["d_cx"]
    require(len(q0)>10 and q0.min()>0.,"invalid ray intersection")
    z=last[uv[:,1],uv[:,0]]
    q=z["disp_q"]/64.
    ok=(q>0)&(q<96)&((z["conf"]&0x52)==0x42)
    agreement=ok&(abs(q-q0)<=.5)
    dist=margin[take]
    return [[int((b&m).sum()) for m in (dist>0.,ok,agreement)]
            for b in ((dist<=2.),(dist>2.)&(dist<=5.),(dist>5.)&(dist<=10.),(dist>10.))]


def predict():
    cv2.setNumThreads(1)
    require(native.connect(),"native")
    versions=sources()
    _, verified=review_history.records()
    rows={}
    for name in (EARLY,SESSION):
        for branch in ("empty_ref","dev_tune"):
            for key,frames,cam in bursts(session(name),branch):
                tag=key[:7]
                state=verified[tag][0]
                require(tag not in rows and data_hash(frames)==state["sensor_sha256"],"sensor mismatch")
                seed=state["review"]
                row=dict(digest=state["sensor_sha256"],cam=cam)
                if "dims" in seed:
                    ev=native.Evidence(frames)
                    row["density"]=density(seed,frames[-1],cam)
                    for mode in ("fixed","free"):
                        try:
                            row[mode]=profile_refit.solve(ev.eyes,ev.observed,seed,cam,rotation=mode=="free")
                        except measure.NUMERIC as exc:
                            row[mode]=dict(reason=str(exc)[:70])
                rows[tag]=row
    require(set(rows)==set(verified) and len(rows)==27 and sources()==versions,"coverage")
    output=OUT/("profile_trial_"+stamp()+".json")
    require(output.resolve()==output and not output.exists(),"out")
    store(output,dict(epoch=97, development_only=True, blind_opened=False, accuracy_verified=False,
                      sources=versions, inputs=review_history.DIGEST, rows=rows))
    vals=np.array([r["density"] for r in rows.values() if "density" in r])
    t=vals.sum(0)
    print("Density",len(vals),"contour, strong, within 0.5 px",t.tolist())
    print("Agree / strong", (t[:,2]/t[:,1]).round(4))
    for k in ("fixed","free"):
        print(k,Counter(row.get(k,{}).get("reason","ok") for row in rows.values() if "density" in row))
    print(output.name,sha(output))


def score(name):
    from outline_score import candidate, lab, history
    require(re.fullmatch(r"profile_trial_\d{8}_\d{6}_\d{6}\.json",name),"receipt")
    path=OUT/name
    require(path.resolve(strict=True)==path,"path")
    digest=sha(path)
    run=get(path)
    _, verified=review_history.records()
    require(run["sources"]==sources() and run["development_only"] and not run["blind_opened"] and
            run["inputs"]==review_history.DIGEST and set(run["rows"])==set(verified), "different solver")
    _,archive,early,table,sizes,empty,_=lab.verify(history.SESSION, history.PREDICTIONS, history.AUDIT,
                                                   history.PRIOR,history.TRANSFER)
    rows=[]
    negatives=[]
    for key, orig in archive.items():
        tag=key[:7]
        trial=run["rows"][tag]
        require(orig["sensor_sha256"]==trial["digest"],"wrong burst")
        initial=verified[tag][0]["review"]
        methods={"baseline":initial}
        for k in ("fixed","free"):
            if k in trial and "dims" in trial[k]:
                methods[k]=candidate(trial,k,trial["cam"])
            else:
                methods[k]=initial
        if key in empty:
            negatives.append(methods)
            continue
        if key in early:
            tier,obj,_=early[key]["key"]
            result={k:lab.dimensional(tier,sizes[obj],v) for k,v in methods.items()}
            role="earlier"
        else:
            result={k:lab.score_item(table[key],v) for k,v in methods.items()}
            role="measured"
        rows.append(dict(partition=role,**result))
    require(len(rows)==21 and len(negatives)==6,"counts")
    summary={}
    for role in ("measured","earlier"):
        for k in ("baseline","fixed","free"):
            metrics=lab.summarized([v for v in rows if v["partition"]==role],negatives,k)
            summary[role+"_"+k]=metrics
            print(role,k,metrics["candidates"],metrics["pass_sides"],metrics.get("pass_all"),
                  metrics["false"],lab.fmt(metrics.get("median_pct",[])))
    out=path.with_name(path.stem+"_report.json")
    require(not out.exists() and out.resolve()==out and digest==sha(path),"evidence")
    store(out,dict(development_only=True,source=digest,summary=summary,sources=sources()))
    print(out.name,sha(out))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--score")
    args=p.parse_args()
    if args.score:
        score(args.score)
    else:
        predict()
