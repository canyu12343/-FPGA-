"""Controlled operator jitter through a frozen RTL depth chain. No camera data.

This is NOT an automatic detection/measurement score. A virtual operator
can see the prescribed projection. Only their four rounded pixel addresses
with imposed motor error are handed to the proposed routine. No simulated
depth, support normal or object parameters enter the routine. All 64 tests
receive the same calls, even for a cropped, occluded or imaginary object.
"""
import argparse
from pathlib import Path
from collections import Counter
import time
from dev_pixels import require,np,cv2,get,store,sha,stamp,RESULTS
from geometry_v11 import measure
from geometry_v11.joint import lines
from geometry_v11.studio import guide_rays as rays,guide_corner as guide
from handling_trial import resolve,trial_path,rig,capacity
from handling_rig_score import table
from room_verify import pixels,brief
from development_bench import check
import experimental_cases as exp
import guide_trial

LEVELS=(1,3)


def inputs():
    # Rectified left image ONLY. Coarse clicks are not physical measurements.
    draws=[]
    rng=np.random.default_rng(12231028)
    for i in range(rig.SIZE):
        g=rig.world(i)
        v=g["position"]+lines.COEFFICIENTS@g["axes"]
        p=rays.suggest(v,rig.CAM)
        delta=rng.uniform(-1.,1.,p.shape)
        draws.append([np.clip(np.rint(p+delta*r),0,[639,479]).astype(int).tolist() for r in LEVELS])
    return draws


def versions(folder):
    return exp.source(folder,[Path(__file__),*guide_trial.files()])


def seal(folder):
    start=time.monotonic()
    cv2.setNumThreads(1)
    baseline=versions(folder)
    manifest=table(folder)
    events=inputs()
    rows=[]
    for i,marks in enumerate(events):
        capacity()
        frames=pixels(folder,i,0,manifest[i,0])
        for f in frames:f.flags.writeable=False
        row=dict(source=manifest[i,0]["eyes"],operator=marks,outcomes=[])
        try:
            c,ev=guide.scene(frames,dict(rig.CAM))
        except measure.NUMERIC as exc:
            row["outcomes"]=[dict(reason=str(exc)[:65]) for _ in LEVELS]
        else:
            for taps in marks:
                record={}
                try:
                    model=guide.compute(frames,c,ev,taps,record)
                except measure.NUMERIC as exc:
                    model=dict(reason=str(exc)[:65])
                check(model,rig.CAM)
                row["outcomes"].append(dict(brief(model),notes=record))
        rows.append(row)
        if not len(rows)%8:print("simulated selections",len(rows),round(time.monotonic()-start,1))
    require(baseline==versions(folder) and len(rows)==rig.SIZE,"inputs moved")
    path=RESULTS/("virtual_click_"+stamp()+".json")
    sig=store(path,dict(receipts=baseline,synthetic=True,operator_projection=True,
             camera=False,automatic=False,levels=list(LEVELS),rows=rows))
    print(path.name,sig,flush=True)
    return path,sig


def evaluate(folder,path,sig):
    require(path.parent==RESULTS and path.resolve()==path and sha(path)==sig,"output changed")
    data=get(path)
    require(data["synthetic"] and not data["camera"] and data["operator_projection"] and
            not data["automatic"] and versions(folder)==data["receipts"],"boundary")
    all_rows=data["rows"]
    records=table(folder)
    for i,trial in enumerate(inputs()):
        require(all_rows[i]["operator"]==trial and all_rows[i]["source"]==records[i,0]["eyes"],"pairing")
    output=[]
    for idx,r in enumerate(LEVELS):
        details=[]
        codes=Counter()
        for i,slot in enumerate(all_rows):
            spec=rig.world(i)
            b=spec["band"]
            entry=slot["outcomes"][idx]
            ok="dims" in entry
            row=dict(i=i,positive=spec["positive"],observed=ok,band=b)
            if not ok:
                row["reason"]=entry["reason"]
                codes[entry["reason"]]+=1
            elif spec["positive"]:
                scales=np.array(entry["dims"])/spec["dimensions"]
                delta=100.*(np.r_[scales,np.prod(scales),entry["rig_range_mm"]/rig.RANGE[b]]-1.)
                row.update(relative=delta.tolist(),sides=bool(max(abs(delta[:3]))<(1.,1.5,2.,3.)[b]),
                           large=bool(max(abs(delta[:3]))>10.))
            details.append(row)
        bad=[o["i"] for o in details if not o["positive"] and o["observed"]]
        bands=[]
        for b in range(4):
            tier=[o for o in details if o["positive"] and o["band"]==b]
            require(len(tier)==10,"wrong counts")
            bands.append([sum(o.get(k,False) for o in tier) for k in ("observed","sides","large")])
        output.append(dict(operator_half_width=r,measurements=bands,negative=bad,causes=dict(codes),items=details))
        print("click test only",r,bands,"controls",bad,codes.most_common(4))
    result=RESULTS/(path.stem+"_review.json")
    print(result.name,store(result,dict(original=sig,automatic=False,simulated_operator=True,levels=output)))
    require(not any(x["negative"] for x in output),"false accept with taps")
    require(all(sum(s[0] for s in x["measurements"])>=4 for x in output),"insufficient solved")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("build")
    p.add_argument("run")
    args=p.parse_args()
    source=resolve(trial_path(args.build),args.run)
    evaluate(source,*seal(source))
