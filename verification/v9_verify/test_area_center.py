"""Re-read all 572 VGA development entries. Verify the reviewed centre against
the independent all-variants receipt, then score from a sealed prediction list.
"""
from area_center import (ROOT,SIM,OUT,Path,datetime,scenes,read_pixels,check,sha,inputs,signature,json,
                             controls,scene,save,np,cv2,collections,argparse,re,location)
from centroid_review_v9 import estimate_center,check_result,METHOD
HERE=Path(__file__).resolve()
BASE=OUT/"area_center_20261220_235400_731326.json"
HASH="78034669b29d256402a525521f1e2b0d97f2f507c6aab522ff686e80c3cddac4"


def origin():
    file=SIM/BASE.stem/"index.json"
    check(sha(BASE)==HASH and sha(file)==json.loads(BASE.read_bytes())["index"],"wrong bank")
    original=json.loads(file.read_bytes())
    check(original["source"]==inputs(),"changed environment")
    files=[HERE,ROOT/"software/host_pc/centroid_review_v9.py",BASE,file]
    return original["rows"],{p.relative_to(ROOT).as_posix():sha(p) for p in files}


def compare(ref,actual):
    old=ref["prior"]
    trial=ref.get("raw_table",{})
    # Independent implementation, acting on immutable prior observations.
    expected=False
    if old.get("found") and old.get("evidence") not in ("q6_aligned","two_eyes_q6_ring") and "results" in trial:
        v=trial["results"]["balanced"]
        expected=bool(trial["sampled_area"]>=.75 and v["maximum_weight"]<=.03125 and
                      v["effective"]>=64 and abs(trial["median_residual_px"])<=.125)
    check(("xyz_mm" in actual)==expected,"unexpected selection")
    if expected:
        check(all(actual[t]==value for t,value in v.items()),"changed center")
        for key in ("sampled_area","median_residual_px","pixels","matched"):
            check(actual[key]==trial[key],"changed support")
    else:check(set(actual)=={"method","reason"} and bool(actual["reason"]),"reject output")


def regression(v,loc,cal):
    for k,x in (("effective",0.),("maximum_weight",.05),("sampled_area",.7),("overlap",.3),
                ("median_residual_px",-.151),("pixels",20),("matched",0),("rms",3.),
                ("u",v["u"]+.1),("v",v["v"]+.1),("xyz_mm",[100.,100.,0.]),("method","altered")):
        try:check_result(dict(v,**{k:x}),loc,cal)
        except ValueError:continue
        raise AssertionError("accepted "+k)


def recover():
    frozen,meta=origin()
    data={}
    for name,row,loc in scenes():
        check(row["raw"]==frozen[name]["raw"],"other raster")
        images=read_pixels(row["raw"]) if loc["found"] else None
        v=estimate_center(images,row["cal"],loc)
        compare(frozen[name],v)
        if images:check(signature(images)==row["raw"],"changed frame")
        if "xyz_mm" in v:regression(v,loc,row["cal"])
        data[name]=v
    check(len(data)==572 and origin()[1]==meta,"incomplete")
    return dict(method=METHOD,sources=meta,results=data,physical=False,train_only=True)


def stats(batch):
    group=[r for r in batch if r["positive"]]
    sample=[r for r in group if r["localized"]]
    def metric(key):
        errors=[r[key] for r in sample]
        return dict(mm=np.percentile(errors,[50,90,95]).tolist() if errors else [],
                    within10=sum(e<=10. for e in errors),within20=sum(e<=20. for e in errors))
    delta=[r["both"]-r["prior"] for r in sample if r["available"]]
    return dict(total=len(group),localized=len(sample),false=sum(not a["positive"] and a["found"] for a in batch),
                flat=len(batch)-len(group),available=sum(r["available"] for r in batch),
                on_target=len(delta),better=sum(t<0. for t in delta),worse=sum(t>0. for t in delta),
                largest_increase=max(delta,default=None),original=metric("prior"),diagnostic=metric("both"))


def evaluate(file):
    refs=origin()[0]
    bank=json.loads(file.read_bytes())["results"]
    groups=collections.defaultdict(list)
    env=controls()
    rows={}
    for name,s in bank.items():
        r=refs[name]
        loc=r["prior"]
        z,t=scene(r,env)
        scope,g,i=r["key"]
        available="xyz_mm" in s
        row=dict(key=r["key"],z=z,positive=t is not None,found=loc["found"],available=available,
                 localized=False,why=s.get("reason"))
        if t and loc["found"]:
            ref,box=t[1][-2:]
            a=location(loc,ref,box)
            b=location(dict(loc,**s),ref,box) if available else a
            row.update(localized=a["localized"],iou=a["iou"],prior=a["surface_mm"],both=b["surface_mm"])
        rows[name]=row
        for tag in ("all",g,str(z)):groups[scope+"."+tag].append(row)
        groups["range."+str(z)].append(row)
    summary={key:stats(v) for key,v in sorted(groups.items())}
    return dict(train_only=True,physical=False,live=False,prior_unchanged=True,
                index=sha(file),stats=summary,rows=rows)


def main():
    cv2.setNumThreads(1)
    p=argparse.ArgumentParser()
    p.add_argument("--check",type=Path)
    args=p.parse_args()
    if args.check:
        f=args.check.resolve()
        check(f.parent==OUT and re.fullmatch(r"area_review_\d{8}_\d{6}_\d{6}\.json",f.name),"receipt")
        folder=SIM/f.stem
    else:
        folder=SIM/("area_review_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
        folder.mkdir()
        f=OUT/(folder.name+".json")
    print(folder,flush=True)
    data=recover()
    idx=folder/"index.json"
    if not args.check:save(idx,data)
    check(json.loads(idx.read_bytes())==data,"different index")
    result=evaluate(idx)
    if not args.check:save(f,result)
    check(json.loads(f.read_bytes())==result,"different score")
    for scope in ("legacy","transfer","nominal","offset","wire"):
        s=result["stats"][scope+".all"]
        print(scope,s["total"],s["on_target"],s["worse"],s["largest_increase"],s["original"]["mm"],s["diagnostic"]["mm"])
    print("PASS",f,sha(f))


if __name__=="__main__":main()

