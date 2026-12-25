"""Compare the guarded and medoid position policies and replay raw OSC9 inputs."""
from location_score import source,candidates,summary
from score import refs
from train_io import image,catalog,require,sha,store,ROOT,INPUT_SHA,SIM,get,Path,stamp,np
from position_fit_v10 import decide,solve,METHOD
from time import perf_counter
import sys

def sources():
    return dict(source(),location_score=sha(Path(__file__).with_name("location_score.py")),
                position_fit=sha(ROOT/"software/host_pc/position_fit_v10.py"),position_trial=sha(Path(__file__)))
def cache():
    a,b=[get(SIM/(f+".json"))["data"] for f in ("pose_a","profile_a")]
    t,u=[get(SIM/(f+".json"))["data"] for f in ("pose_relief_a","relief_a")]
    for k,entry in candidates():
        rec={}
        for n,r in entry.items():
            fit,obs=(a,t) if n=="observed" else (b,u)
            if "position" not in r[1]:continue
            h=r[0]
            full=dict(seed=h,**obs[k],poses=dict(start=h["start"],**fit[k]["poses"]))
            for tag in ("outer","seams"):full[tag+"_fit"]=fit[k].get(tag,{})
            rec[n]=full
        yield k,rec

def predict():
    pinned=sources()
    inputs,_=catalog()
    out={}
    for k,rec in cache():
        loc=inputs[k]["loc"]
        row={"raw":inputs[k]["raw"]}
        for method in ("guard","medoid"):
            opt={}
            for name,e in rec.items():
                opt[name]=e
                if decide(loc,opt,consensus=method=="medoid")["source"]==name:break
            row[method]=decide(loc,opt,consensus=method=="medoid")
        out[k]=row
    require(sources()==pinned and set(out)==set(inputs),"incomplete replay")
    return dict(sha=INPUT_SHA,sources=pinned,train_only=True,physical=False,data=out,method=METHOD)

def evaluate(path):
    from camera_eval import location
    bag=get(path)
    require(bag["sha"]==INPUT_SHA and bag["sources"]==sources(),"different code")
    inputs,_=catalog()
    rows=[]
    for k,z,key,obj in refs():
        raw=inputs[k]
        item=bag["data"][k]
        require(raw["raw"]==item["raw"],"different input")
        def score(v):return location(v,*obj[1][-2:]) if obj else dict(found=v["found"])
        rec=dict(i=k,key=key,raw=raw["raw"],positive=bool(obj),range_mm=z,previous=score(raw["loc"]))
        for method in ("guard","medoid"):
            x=item[method]
            y=score(dict(found=x["found"],reason="no_evidence",**x.get("position",{})))
            rec[method]=dict(y,route=x["route"],source=x["source"])
        rows.append(rec)
    require(len(rows)==572,"incomplete scenes")
    tables={}
    for method in ("guard","medoid"):
        sub=[dict(e,now=e[method],route=e[method]["route"]) for e in rows]
        t={"all":summary(sub)}
        for z in (500,1000,2000,3000):t[str(z)]=summary([e for e in sub if e["range_mm"]==z])
        for g in ("legacy","offset","nominal","wire","transfer"):t[g]=summary([e for e in sub if e["key"][0]==g])
        tables[method]=t
        print(method,t["all"])
        for s in ("500","1000","2000","3000"):print(s,t[s]["now"]["localized"],t[s]["now"]["xyz_mm"])
    return dict(train_only=True,physical=False,prediction=sha(path),data=rows,stats=tables)

def run():
    path=SIM/"position_c.json"
    print(store(path,predict(),True))
    print(store(SIM/"position_c_scores.json",evaluate(path),True))

def replay(tags,method):
    path=SIM/"position_c.json"
    bag=get(path)
    require(bag["sources"]==sources() and bag["sha"]==INPUT_SHA,"inconsistent signatures")
    inputs,_=catalog()
    start=perf_counter()
    errors=[]
    for i,k in enumerate(tags):
        item=inputs[k]
        live,rec=solve(*image(item["raw"]),item["cal"],consensus=method=="medoid")
        expected=bag["data"][k][method]
        def close(a,b):
            if type(a)==dict:return a.keys()==b.keys() and all(close(a[k],b[k]) for k in a)
            if type(a)==list:return np.allclose(a,b,rtol=1.e-8,atol=1.e-6)
            if type(a)==float:return abs(a-b)<1.e-6
            return a==b
        if not close(expected,live):
            errors.append(dict(i=k,expected=expected,actual=live,kernel=rec["location"].get("kernel")))
            print("different",k,flush=True)
        if (i+1)%25==0:print(i+1,"elapsed",round(perf_counter()-start,1),flush=True)
    report=dict(train_only=True,physical=False,inputs=INPUT_SHA,sha=sha(path),sources=sources(),method=method,
                keys=tags,errors=errors,elapsed=perf_counter()-start)
    out=SIM/("position_replay_"+stamp()+".json")
    print(out,store(out,report))
    require(not errors,"not reproducible")

if __name__=="__main__":
    if len(sys.argv)==1:run()
    else:
        method=sys.argv[1]
        require(method in ("guard","medoid"),"unknown policy")
        tags=sys.argv[2:] or list(map(str,range(572)))
        replay(tags,method)
