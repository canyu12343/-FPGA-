"""Additional static exposures on TRAIN only. Never merge enrollment groups.

Sequential pairs within the same capture series, no cross-material or cross-
range fusion. Evaluating same-object grouping is separate from solving pose.
"""
from train_io import ROOT,SIM,OUT,Path,get,store,require,sha,sys,stamp,np
from policy_trial import load_bank
from paired_modes import pairs
from strip_trial import read
from selection_trial import pins,load
from geometry_v10.multiview import Input,solve
from contest_record_v9 import dump
from collections import Counter
from time import perf_counter
import re,json

def inputs(name):
    tag,images,bank,raw=read(name)
    require(tag=="matrix","wrong split")
    prev,pos=load(tag)
    f=SIM/f"select_{name}.json"
    rec=get(f)
    require(rec["sources"]==pins(tag,raw) and rec["train_only"] and not rec["physical"],"ineligible")
    before=rec["rows"]
    require(pos.keys()==before.keys()==images.keys()==bank.keys(),"data mismatch")
    return pos,before,bank

def pin(name):
    require(re.fullmatch(r"strips_matrix_\d{8}_\d{6}_\d{6}",name),"wrong split")
    files=[Path(__file__),SIM/f"select_{name}.json",SIM/"refit_matrix_a.json",SIM/"bundle_matrix_a.json",
           Path(__file__).with_name("paired_modes.py")]
    files+=list((ROOT/"software/host_pc").glob("*.py"))
    files+=[ROOT/f"software/host_pc/geometry_v10/{k}.py" for k in ("profiled_panels","multiview")]
    return {p.name:sha(p) for p in files}

def groups(name):
    pos,before,bank=inputs(name)
    def entries():
        for k,h,a,cam in pairs():
            require(before[k]["digest"]==h,"inconsistent exposure")
            yield k,h,Input(a,cam,pos[k],bank[k])
    it=entries()
    for x in it:
        y=next(it)
        u,v=x[0].split("_"),y[0].split("_")
        j=int(u[1].split(".")[0])
        require(x[1]!=y[1] and u[0]==v[0] and j%2==0 and j+1==int(v[1].split(".")[0]),"unexpected pair")
        yield x,y

def run(name):
    sig=pin(name)
    start=perf_counter()
    joint=[]
    for a,b in groups(name):
        v=[a[2],b[2]]
        t=perf_counter()
        fits={}
        for mode in ("adaptive","tiles","rims"):
            fits[mode]=json.loads(dump(solve(v,mode=mode,same_upright_object=True)))
        joint.append(dict(keys=[a[0],b[0]],hashes=[a[1],b[1]],fits=fits,elapsed=perf_counter()-t))
        if len(joint)%10==0:print(len(joint),round(perf_counter()-start,1),flush=True)
    require(pin(name)==sig and len(joint)==80,"incomplete")
    f=SIM/f"two_view_{stamp()}.json"
    print(f,store(f,dict(parent=name,train_only=True,physical=False,multi_pose=True,sources=sig,rows=joint)),flush=True)

def score(stem):
    from policy_score import truth,geometry,dist
    from paired_modes import roster
    require(re.fullmatch(r"two_view_\d{8}_\d{6}_\d{6}",stem),"unknown id")
    f=SIM/(stem+".json")
    trial=get(f)
    name=trial["parent"]
    require(trial["sources"]==pin(name) and trial["train_only"] and not trial["physical"] and trial["multi_pose"],
            "not an eligible test")
    pos,before,_=inputs(name)
    catalog={v["file"]:v["info"] for v in roster()}
    label={k:(z,g,m) for k,z,g,m in truth("matrix")}
    rows=[]
    for i,pair in enumerate(trial["rows"]):
        a,b=map(catalog.get,pair["keys"])
        require(all(a[k]==b[k] for k in ("scene","z","truth","raised")) and a["pitch"]!=b["pitch"],"wrong linkage")
        record=[]
        for idx,k in enumerate(pair["keys"]):
            z,g,m=label[k]
            require(pair["hashes"][idx]==before[k]["digest"] and bool(m),"modified exposure")
            s=before[k]["shape"]
            item=dict(pair=i,key=k,z=z,material=k.split("_")[0],pitch=catalog[k]["pitch"],
                      retained=s["state"]=="v9_retained",thin=min(a["truth"])<=16)
            if s["state"]!="unresolved":item["single"]=geometry(s,m,z)
            for mode,h in pair["fits"].items():
                require(h["diagnostic_only"] and not h["field_verified"],"unsafe claim")
                if h["state"]=="diagnostic":
                    entry=h["items"][idx]
                    require(pos[k]["found"] and not entry["field_verified"],"invented size")
                    item[mode]=geometry(entry,m,z)
                    if not h["cautions"] and mode=="adaptive":item["qualified_pair"]=item[mode]
            if "single" in item:item["inspect"]=item["single"]
            if not item["retained"] and "qualified_pair" in item:item["inspect"]=item["qualified_pair"]
            record.append(item)
        for mode in ("adaptive","tiles","rims","qualified_pair"):
            require(record[0].get(mode,{}).get("err_pct")==record[1].get(mode,{}).get("err_pct"),"unequal estimates")
        rows.extend(record)
    require(len(rows)==len(set(r["key"] for r in rows))==160,"coverage")
    result={}
    for key in ("all","far","thin_far","other_far","white","carton",500,1000,2000,3000):
        cases=[r for r in rows if key in ("all",r["z"],r["material"]) or
               (r["z"]>=2000 and key in ("far","thin_far" if r["thin"] else "other_far"))]
        a=dict(n=len(cases),pairs=len(cases)//2)
        for h in ("single","adaptive","tiles","rims","qualified_pair","inspect"):
            t=[c[h] for c in cases if h in c]
            def ok(r,v):return r.get(v,{}).get("good",False)
            a[h]=dict(fit=len(t),good=sum(e["good"] for e in t),
                both_good=sum(all(ok(r,h) for r in cases[j:j+2]) for j in range(0,len(cases),2)),
                large=sum(e["max_pct"]>=10 for e in t),max_pct=dist([e["max_pct"] for e in t]),
                center_mm=dist([e["center_mm"] for e in t if "center_mm" in e]),
                corner_mm=dist([e["corner_max_mm"] for e in t if "corner_max_mm" in e]),
                gain=sum(ok(r,h) and not ok(r,"single") for r in cases),
                loss=sum(not ok(r,h) and ok(r,"single") for r in cases))
        result[str(key)]=a
        print(key,a["n"],*[f"{t} {a[t]['good']} /{a[t]['fit']}" for t in
              ("single","adaptive","tiles","rims","qualified_pair","inspect")],"+",a["inspect"]["gain"],"-",a["inspect"]["loss"])
    errors=Counter(h for r in trial["rows"] for a in [r["fits"]["adaptive"]] for h in
                   (a.get("cautions") or [a.get("reason","clear")]))
    print(errors)
    print(store(OUT/f.name,dict(train_only=True,physical=False,multi_pose=True,trial=sha(f),reasons=dict(errors),
             summary=result,rows=rows),True))

if __name__=="__main__":{"run":run,"score":score}[sys.argv[1]](sys.argv[2])
