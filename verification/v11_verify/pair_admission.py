"""Evaluate geometric admissibility on sealed fits, without target labels.

Two poses from Parcel3D training are different camera placements, each with
its own empty reference. Only Range1 exercises a stationary virtual camera.
No result here tests real capture continuity or operator association.
"""
from range_predict import (deps,restore,folder,identity,m,Path,require,sha,get,store,N)
from dev_pixels import OUT,WORK,np,sys,ROOT
from pair_rig_v10 import measurements,SINGLE,DRIFT,deps as archived_deps
from geometry_v11 import coupled as cf, fixed_session as fs, span_check, contour_covariance
from collections import Counter
import argparse,re

DUO={0:("duo_rig_20261221_210845_050121","e24b9e0cdce2cbbc1db11956cab10141a029dcdb974ad0f832566d08f86322ca"),
     1:("duo_rig_20261221_211103_248229","391c595aa484463016654d798d8e4427b9d475920586f923b4664730c09d3e3f")}


def seal():
    return {**deps(),**{p.relative_to(ROOT).as_posix():sha(p) for p in
        [Path(__file__),Path(fs.__file__),Path(cf.__file__),Path(span_check.__file__),Path(contour_covariance.__file__),Path(__file__).with_name("range_gate.py")]}}


def train(drift):
    d,sig=DUO[drift]
    p=OUT/(d+".json")
    require(sha(p)==sig,"paired file changed")
    record=get(p)
    source=(SINGLE,DRIFT)[drift]
    require(record["train_only"] and not record["physical"] and record["code"]==archived_deps()
            and record["single"]==list(source) and record["mode"]=="original","profile")
    pairs=iter(measurements(source))
    for pred in record["rows"]:
        ids,items=zip(next(pairs),next(pairs))
        require(list(ids)==pred["keys"],"pair order")
        xx,yy=[v[0] for v in items]
        cam1,cam2=[dict(zip(m.PARAMS,v[1]["table"]["cam"],strict=True)) for v in items]
        require(cam1==cam2,"calibration")
        def box(q,data):
            return cf.physical(q,data[1]["table"],cam1,data[0][0].shape)
        try:
            singles=[dict(box=box(q[-1]["fit"],q),converged=q[-1]["stats"]["converged"]) if q[-1] else {} for q in items]
            if pred["ok"]:
                a,b=[box(q,item) for q,item in zip(pred["fit"]["poses"],items,strict=True)]
                joint=dict(previous=a,box=b,converged=pred["fit"]["converged"])
            else:joint={}
        except m.NUMERIC as e:
            yield ids,None,None,cam1,None,None,str(e),sig,None
            continue
        check=cf.consistency(*items,cam1) if all(singles) else None
        if check and pred["ok"]:check["model"]=pred["fit"]
        yield ids,xx,yy,cam1,singles,joint,"",sig,check


def analytic(tag,label):
    parent=folder(tag)
    _,_,geom,_,_,proof=identity(get(parent/"group_00"/"summary.json")["inputs"]["key"])
    cam=m.camera(geom)
    pin=deps()
    for n in range(8):
        g=parent/("group_%02d"%n)
        p=g/("predictions_"+label+".json")
        data=get(p)
        src=g/"summary.json"
        meta=get(src)
        require(data["synthetic"] and data["code"]==pin and data["provenance"]==sha(src)
            and meta["inputs"]==proof and data["index"]==n and proof["generated_in_memory"]
            and not proof["physically_captured"],"identity")
        for j in (1,4,7):
            a,b=data["results"][j:j+2]
            items=meta["frames"][j-1:j+2]
            require([a["source"],b["source"]]==[k["hash"] for k in items[1:]],"different pair")
            frames=[restore(g,k,geom) for k in items]
            issue=any(m.describe(f)["dim"] for f in frames)
            issue|=any(v.std()<=4 or (v>=250).mean()>=.15 for v in m.planes(frames[0])[:2])
            singles=[r["estimates"]["fixed"] for r in (a,b)]
            # Reproduce only the existing per-view estimates to recover
            # the optimizer's local covariance (absent in earlier summaries).
            check=None
            if all(row.get("box") for row in singles):
                blank=tuple(x.astype("f") for x in m.planes(frames[0])[:2])
                packs=[]
                for entry,r in zip(frames[1:],singles,strict=True):
                    value,bundle=cf.ref.solve(m.planes(entry),cam,blank)
                    require(np.allclose(value["box"]["dims"],r["box"]["dims"],atol=.0001)
                       and value["converged"]==r["converged"],"not the sealed estimate")
                    packs.append(bundle)
                check=cf.consistency(*packs,cam)
                if not check["independent"] and b["estimates"]["pair"].get("box"):
                    decision,fit=cf.share(tuple(packs),cam)
                    require(np.allclose(decision["box"]["dims"],b["estimates"]["pair"]["box"]["dims"]),"joint solver changed")
                    check["model"]=fit
            print("pair",n,j,flush=True)
            yield [n,j+1],m.planes(frames[1]),m.planes(frames[2]),cam,singles,b["estimates"]["pair"],(
                    "lighting" if issue else ""),sha(p),check


def evaluate(item):
    k,a,b,cam,singles,joint,reason,h,independent=item
    out=dict(key=k,source=h,prior=False,admitted=False,consistent=False)
    if reason:return dict(out,reason=reason)
    try:
        x,y=[cf.prepare(v,q,cam) for v,q in zip(singles,(a,b))]
        out.update(first=x["standalone"],second=y["standalone"])
        if out["first"] and out["second"] and joint.get("box"):
            try:
                fs.verify_pair(x,y,dict(joint),a,b,cam)
                out["prior"]=True
            except m.NUMERIC:pass
        trial=cf.admit(x,y,joint,a,b,cam)
        out.update(admitted=True,angle=trial["view_change_deg"],delta=trial["contour_change_px"],
                spans=trial["box"]["dims"],centers=[trial[n]["xyz"] for n in ("previous","box")],
                distance=[trial[n]["rig_range_mm"] for n in ("previous","box")])
        if independent:
            out["association"]=cf.evidence(independent,independent.get("model"))
            out["consistent"]=True
    except m.NUMERIC as e:out["reason"]=str(e)
    return out


def run(tag,series,label):
    path=WORK/("permit_"+tag+".json")
    require(re.fullmatch(r"[A-Za-z0-9]+",tag) and label.isalnum() and not path.exists(),"new run required")
    version=seal()
    results={}
    for prefix,stream,n in (("train",train(0),40),("drift",train(1),40),
                             ("analytic",analytic(series,label),24)):
        results[prefix]=r=[evaluate(item) for item in stream]
        require(len(r)==n,"truncated")
        print(prefix,"original",sum(v["prior"] for v in r),"joint",sum(v["admitted"] for v in r),"checked",sum(v["consistent"] for v in r),
              Counter(v.get("reason","ok") for v in r),flush=True)
    require(seal()==version,"solver changed")
    print(store(path,dict(code=version,results=results,series=series,label=label,
               generated_only=True,not_an_accuracy_test=True),True))

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("tag")
    p.add_argument("series")
    p.add_argument("label")
    a=p.parse_args()
    run(a.tag,a.series,a.label)
