"""Integer optics-plus-depth candidate. Read-only sealed TRAIN archive."""
from desk_dev_source import (Path,OUT,SIM,sha,save,json,datetime,verified,STORE,read_pixels,check,
                             collections,argparse,cv2)
from support_scan import controls,scene,candidate_view,location
from row_height import np,inference,decide
import re
HERE=Path(__file__).resolve()


def pins():
    return {p.name:sha(p) for p in (HERE,HERE.with_name("row_height.py"),HERE.with_name("support_hw.py"),
            HERE.with_name("support_scan.py"),STORE/"index.json")}


def predict(folder,create):
    sources=pins()
    inputs=verified()
    idx={}
    for name,row in inputs.items():
        raw=row["raw"]
        if raw in idx:continue
        a=inference(*read_pixels(raw))
        p=folder/(raw+".json")
        if create:save(p,a)
        check(json.loads(p.read_bytes())==a,"observation mismatch")
        idx[raw]=sha(p)
        if len(idx)%100==0:print(datetime.now(),len(idx),flush=True)
    check(len(idx)==452 and len(inputs)==572 and sources==pins(),"incomplete inputs")
    return dict(sources=sources,files=idx),inputs


def evaluate(folder,idx,inputs):
    env=controls()
    summary=collections.defaultdict(dict)
    rows=[]
    for name,row in inputs.items():
        raw=row["raw"]
        f=folder/(raw+".json")
        check(sha(f)==idx["files"][raw],"stale predictions")
        a=json.loads(f.read_bytes())
        check(a["pick"]==decide(a["stats"]),"voting mismatch")
        dist,ref=scene(row,env)
        scores={}
        for method,rank in a["pick"].items():
            r=candidate_view("h2",dict(ccl=a["ccl"],rank=rank),row["cal"])
            z=location(r,*ref[1][-2:]) if ref is not None else dict(found=r["found"])
            scores[method]=z
            for family in ("all",row["key"][1],str(round(dist/100)*100)):
                group=summary[row["key"][0]+"."+family]
                stats=group.setdefault(method,dict(objects=0,flat=0,hit=0,bad_box=0,miss=0,flat_false=0,overflow=0))
                stats["overflow"]+=int(a["ccl"]["overflow"])
                if ref is None:
                    stats["flat"]+=1
                    stats["flat_false"]+=int(z["found"])
                else:
                    stats["objects"]+=1
                    stats["hit" if z["localized"] else "bad_box" if z["found"] else "miss"]+=1
        rows.append(dict(key=row["key"],raw=raw,dist=dist,raised=ref is not None,scores=scores))
    return dict(run=folder.name,train_only=True,physical=False,rtl=False,pc_changed=False,
                index=sha(folder/"index.json"),summary=dict(summary),rows=rows)


if __name__=="__main__":
    cv2.setNumThreads(1)
    p=argparse.ArgumentParser()
    p.add_argument("--check",type=Path)
    a=p.parse_args()
    if a.check:
        out=a.check.resolve()
        check(out.parent==OUT and re.fullmatch(r"desk_photo_\d{8}_\d{6}_\d{6}\.json",out.name),"path")
        folder=SIM/out.stem
    else:
        folder=SIM/("desk_photo_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
        folder.mkdir()
        out=OUT/(folder.name+".json")
    print(folder,flush=True)
    idx,inputs=predict(folder,not a.check)
    if not a.check:save(folder/"index.json",idx)
    check(idx==json.loads((folder/"index.json").read_bytes()),"index changed")
    report=evaluate(folder,idx,inputs)
    if not a.check:save(out,report)
    check(report==json.loads(out.read_bytes()),"different results")
    for group,x in report["summary"].items():
        if group.endswith(".all"):
            print(group,[(k,v["hit"],v["flat_false"],v["bad_box"]) for k,v in x.items()])
    print("PASS",out,sha(out))
