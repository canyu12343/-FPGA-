"""Score the paired virtual sampling density study. No physical mode is selected."""
import argparse,json,zipfile
from pathlib import Path
from temporal_report import (require,encode,sha,OUT,PATHS,DEST,count_face,review,group,METHODS,
                             load,stats)
from roi_exchange import poses,bundle,plans
ZIP="8006ab3f4eadeff808a229dca7b9a8d510ad3a877be719c27904c9cb611e5fa5"
RAW=OUT/"return"/"field2_8006ab3f4ead.json"
BASE="88e6884632500f0e61260661978ac114efa1009a717bc97321682af2113c8776"
TARGET=OUT.parent/"field2_train_v9.json"


def check_archive():
    p=OUT/("PG200_field2_"+ZIP[:12]+".zip")
    payload=bundle()
    require(sha(p.read_bytes())==ZIP,"unexpected field experiment")
    with zipfile.ZipFile(p) as z:
        require(z.namelist()==sorted(payload) and all(z.read(k)==v for k,v in payload.items()),"changed payload")
    a,b=plans("far"),poses()
    require(len(a)==len(b)==80,"wrong partition")
    for left,right in zip(a,b):
        orig,changed=left["design"],right["design"]
        require(left["finish"]==right["finish"] and orig.keys()==changed.keys(),"wrong surface")
        for k in orig:
            if k in ("du","dv"):require(orig[k]*2==changed[k],"physical position")
            elif k=="cam":
                require(changed[k]==dict(orig[k],fx=1172.,fy=1172.),"unexpected calibration")
            else:require(orig[k]==changed[k],"unpaired "+k)
    return sha(payload["job.json"])


def score_pair(a,b):
    require(len(a)==len(b)>0,"missing pair")
    before,after=group(a),group(b)
    delta={}
    for key in METHODS:
        old,new=before["methods"][key],after["methods"][key]
        effect={}
        for stage in ("initial","released"):
            def success(x):return bool(x["methods"].get(key,{}).get(stage,{}).get("ok"))
            def have(x):return stage in x["methods"].get(key,{})
            gained=[x["key"] for x,y in zip(a,b) if not success(x) and success(y)]
            lost=[x["key"] for x,y in zip(a,b) if success(x) and not success(y)]
            both=[(x,y) for x,y in zip(a,b) if have(x) and have(y)]
            effect[stage]=dict(gain=gained,loss=lost,paired=len(both),
                before=sum(success(x) for x,y in both),after=sum(success(y) for x,y in both))
            require(new[stage]["ok"]-old[stage]["ok"]==len(gained)-len(lost),"bad pairing")
        effect["box_rate_diff"]=new["box_rate"]-old["box_rate"]
        # Compare in nominal disparity mm sensitivity units, not raw pixels alone.
        # This is a local derivative evaluated at the scene centre, not full depth MAE.
        for name,fx,seq in (("wide",586.,a),("narrow",1172.,b)):
            effect[name+"_local_mm"]=stats(
                x["methods"][key]["mae"]*x["z"]**2/(fx*30.4) for x in seq
                if key in x["methods"] and x["methods"][key]["mae"] is not None)
        delta[key]=effect
    return dict(n=len(a),wide=before,narrow=after,difference=delta,pixel_area_ratio=stats(
        y["pixels"]/x["pixels"] for x,y in zip(a,b)))


def evaluate():
    identifier=check_archive()
    record=RAW.read_bytes()
    obj=json.loads(record)
    require(record==encode(obj) and set(obj)=={"setup","rows"},"bad return")
    require(sha(DEST.read_bytes())==BASE,"wrong control")
    old,manifest=load("far",PATHS["far"])
    setup=obj["setup"]
    cfg=manifest["setup"]
    require(setup==dict(cfg,job=identifier,python=setup["python"]) and setup["n"]==len(obj["rows"])==80,"worker settings")
    require(json.loads(DEST.read_bytes())["rows"][80:]==old,"unexpected control records")
    seq=poses()
    new=[]
    for i,(pred,item,orig) in enumerate(zip(obj["rows"],seq,old,strict=True)):
        v=review("field2",i,pred,item,count_face(item["design"]))
        require(all(v[k]==orig[k] for k in ("pose","finish","z","pitch")) and
                v["input"]!=orig["input"] and v["seal"]!=orig["seal"],"incorrect pair")
        new.append(v)
    require(len(set(v["input"] for v in old+new))==160,"repeated exposure set")
    groups={}
    for z in (None,2000,3000):
        for f in (None,"white","carton"):
            idx=[i for i,x in enumerate(old) if z in (None,x["z"]) and f in (None,x["finish"])]
            groups[str(z or "all")+"."+(f or "all")]=score_pair([old[i] for i in idx],[new[i] for i in idx])
    inputs=[Path(__file__),Path(__file__).with_name("roi_exchange.py"),
            Path(__file__).with_name("temporal_report.py"),Path(__file__).with_name("temporal_exchange.py")]
    return dict(train_only=True,physical=False,includes_station_motion=False,old=BASE,new=sha(record),
                sources={p.name:sha(p.read_bytes()) for p in inputs},archive=ZIP,narrow_setup=setup,
                group=groups,rows=new)


def main():
    p=argparse.ArgumentParser()
    p.add_argument("--check",type=Path)
    p.add_argument("--archive-only",action="store_true")
    opt=p.parse_args()
    if opt.archive_only:
        print("PASS source pairing",check_archive())
        return
    d=evaluate()
    body=encode(d)
    f=opt.check or TARGET
    if not opt.check and not f.exists():
        with f.open("xb") as out:out.write(body)
    require(f.read_bytes()==body,"changed diagnostic")
    for k,e in d["group"].items():
        print(k,"area",round(e["pixel_area_ratio"]["p50"],3))
        for name in ("last","upper","pre"):
            def desc(v):
                s=e[v]["methods"][name]
                return "%d %d/%d %.1f"%(s["initial"]["ok"],s["released"]["ok"],s["released"]["bad"],100*s["box_rate"])
            print(name,desc("wide"),"->",desc("narrow"))
    print("PASS paired optical study, no field",f,sha(body))


if __name__=="__main__":main()

