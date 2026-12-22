"""Apply a geometric estimator to the entire camera-free HDL development matrix.

Only eight measured pixel planes and physical intrinsics reach the estimator.
Neither its execution nor its release policy sees scenario keys or truth.
The independent second exposures are handled by the separate refit harness.
"""
import time
from collections import Counter
from pathlib import Path
import re
from dev_pixels import cv2,np,get,sha,store,stamp,require,ROOT,RESULTS
from development_bench import check
from handling_trial import capacity,rig
from handling_rig_score import table,versions
from room_verify import pixels,brief
from geometry_v11.optics import native


def source(folder,scripts):
    extra={p.relative_to(ROOT).as_posix():sha(p) for p in set(scripts)|{Path(__file__)}}
    return dict(upstream=versions(folder),experiment=extra)


def run(folder,title,methods,engine,files):
    require(re.fullmatch(r"[a-z0-9_]+",title) and methods and len(methods)==len(set(methods)),
            "expected unique method names")
    require(native.connect(),"native evidence")
    cv2.setNumThreads(1)
    lock=source(folder,files)
    records=table(folder)
    start=time.monotonic()
    rows=[]
    for i in range(rig.SIZE):
        capacity()
        packet=pixels(folder,i,0,records[i,0])
        for p in packet:p.flags.writeable=False
        ts=time.perf_counter()
        outputs=engine(packet,dict(rig.CAM))
        rec={"ms":(time.perf_counter()-ts)*1000.,"input":records[i,0]["eyes"]}
        for name in methods:
            value=outputs[name]
            check(value,rig.CAM)
            rec[name]=brief(value)
            if "diagnostic" in value:rec[name]["diagnostic"]=value["diagnostic"]
        rows.append(rec)
        if not len(rows)%8:print("assessed",len(rows),round(time.monotonic()-start,2),flush=True)
    require(lock==source(folder,files),"solver changed during trial")
    path=RESULTS/("stress_"+title+"_"+stamp()+".json")
    digest=store(path,dict(versions=lock,methods=list(methods),synthetic=True,camera=False,rows=rows))
    print(path.name,digest,flush=True)
    return path,digest


def score(folder,files,path,sig,strict):
    require(path.parent==RESULTS and path.resolve()==path and sha(path)==sig,"corrupt prediction")
    saved=get(path)
    require(saved["synthetic"] and not saved["camera"] and len(saved["rows"])==rig.SIZE and
            source(folder,files)==saved["versions"],"wrong source")
    proof=table(folder)
    summary={}
    for name in saved["methods"]:
        hist=Counter()
        table_out=[]
        for i,row in enumerate(saved["rows"]):
            require(proof[i,0]["eyes"]==row["input"],"mispaired input")
            shape=row[name]
            truth=rig.world(i)
            b=truth["band"]
            positive=truth["positive"]
            rec=dict(i=i,stage=truth["mode"],tier=b,positive=positive,observation="dims" in shape)
            table_out.append(rec)
            hist["in" if positive else "controls"]+=1
            if "dims" not in shape:
                rec["reason"]=shape["reason"]
                continue
            if not positive:
                hist["false"]+=1
                continue
            rel=np.asarray(shape["dims"])/truth["dimensions"]
            errs=100.*(np.r_[rel,np.prod(rel),shape["rig_range_mm"]/rig.RANGE[b]]-1.)
            limit=(1.,1.5,2.,3.)[b]
            high=np.max(abs(errs[:3]))
            rec.update(relative=errs.tolist(),max_side=float(high))
            for kind in ("all",str(round(rig.RANGE[b]))):
                hist[kind+"_seen"]+=1
                hist[kind+"_pass"]+=int(high<limit)
                hist[kind+"_joint"]+=int(max(abs(errs))<limit)
                hist[kind+"_over10"]+=int(high>10.)
        detail=[r["relative"] for r in table_out if "relative" in r]
        tails=np.percentile(np.abs(detail),[50,90],axis=0).tolist() if detail else None
        negative=[r["i"] for r in table_out if not r["positive"] and r["observation"]]
        require(hist["in"]==40 and hist["controls"]==24,"incomplete roster")
        print(name,hist["all_seen"],hist["all_pass"],hist["all_joint"],hist["all_over10"],
              "by range",[(hist[q+"_seen"],hist[q+"_pass"]) for q in ("500","1000","2000","3000")],
              "false",negative,"median",np.round(tails[0],3) if tails else "none")
        summary[name]=dict(counts=dict(hist),negative=negative,tails=tails,items=table_out)
    out=RESULTS/(path.stem+"_score.json")
    print(out.name,store(out,dict(prediction=path.name,digest=sig,synthetic=True,camera=False,
            methods=summary,ms=np.percentile([r["ms"] for r in saved["rows"]],[50,90]).tolist())))
    for name in strict:
        data=summary[name]
        require(not data["negative"] and data["counts"].get("all_seen",0)>0,"failed controls")
    return summary
