"""Scoring only. No reference, dimension, grouping or range is sent to the fitter."""
from train_io import (ROOT,SIM,OUT,stamp,sha,store,get,require,catalog,INPUT_SHA,META_SHA,
                      np,Path)
from collections import Counter
import sys
LEVELS={500:1.,1000:1.5,2000:2.,3000:3.}
def refs():
    from sample_support import scene, controls
    _,meta=catalog()
    cfg=controls()
    for k,row in meta.items():
        z,obj=scene(row,cfg)
        yield k,int(z),row['key'],obj

def dimensions(a,m,z):
    a=np.asarray(a,float)
    b=np.asarray(m["dims"],float)
    a=np.r_[np.sort(a[:2])[::-1],a[2]]
    b=np.r_[np.sort(b[:2])[::-1],b[2]]
    require(a.shape==b.shape==(3,) and np.isfinite(a).all() and min(a)>0,"invalid dimensions")
    e=(np.r_[a,np.prod(a)]/np.r_[b,np.prod(b)]-1.)*100.
    return dict(dimensions_mm=a.tolist(),err_pct=e.tolist(),max_pct=float(max(abs(e))),
                good=bool(max(abs(e))<LEVELS[z]))

def dist(v,p=(50,90)):
    return np.round(np.percentile(v,p,axis=0),4).tolist() if len(v) else []

def summarize(rows):
    stats={}
    for level in ("all",*LEVELS):
        r=[e for e in rows if level=="all" or e["z"]==level]
        pos=[e for e in r if e["box"]]
        neg=[e for e in r if not e["box"]]
        t=dict(n=len(pos),flat=len(neg),prepared=sum(e["seed"] for e in pos),
               flat_seeds=sum(e["seed"] for e in neg),
               base_found=sum(e["base"].get("localized",False) for e in pos),
               base_false=sum(e["base"]["found"] for e in neg))
        for tag in sorted(set(a for e in pos for a in e['methods'])):
            a=[e["methods"][tag] for e in pos if tag in e["methods"]]
            t[tag]=dict(n=len(a),pass_count=sum(v["good"] for v in a),
                        abs_pct=dist(np.abs([v["err_pct"] for v in a])),
                        max_pct=dist([v["max_pct"] for v in a]),
                        center_mm=dist([v["center_mm"] for v in a]))
        stats[str(level)]=t
    return stats
def evaluate(seed_file,variant_file=None):
    from camera_eval import location
    from silhouette_seed_v10 import geometry,unpack
    from seed_bank import read
    index,_=catalog()
    data=read(seed_file)
    pinned=dict(seed=sha(seed_file),inputs=INPUT_SHA,groups=META_SHA,scorer=sha(Path(__file__)))
    extra={}
    if variant_file:
        more=get(variant_file)
        require(more["seed"]==pinned["seed"] and more["train_only"] and not more["physical"]
                and set(more["data"])==set(index),"mixed sources")
        pinned["variant"]=sha(variant_file)
        extra=more["data"]
    rows=[]
    for k,z,key,obj in refs():
        d=data[k]
        loc=index[k]["loc"]
        r=dict(i=k,z=z,key=key,box=bool(obj),seed="start" in d,methods={})
        rows.append(r)
        if not obj:
            r["base"]=dict(found=loc["found"])
            continue
        m,truth=obj
        r["base"]=location(loc,*truth[-2:])
        if not r["seed"]:continue
        world=unpack(d["table"])
        def score(q,sc):
            q=np.asarray(q)
            a=dimensions(q[3:],m,z)
            xyz=geometry(q,sc)[0]
            return dict(a,center_mm=float(np.linalg.norm(xyz-m["center"])))
        r["methods"]["initial"]=score(d["raw"],unpack(d["initial_table"]))
        r["methods"]["aligned"]=score(d["start"],world)
        for name,v in extra.get(k,{}).get("poses",{}).items():
            r["methods"][name]=score(v,world)
    require(len(rows)==572 and sum(a["box"] for a in rows)==411,"missing observations")
    require(pinned["seed"]==sha(seed_file) and
            (not variant_file or sha(variant_file)==pinned["variant"]),"changed inputs")
    return dict(train_only=True,physical=False,pins=pinned,rows=rows,metrics=summarize(rows))

def show(data):
    for level,t in data["metrics"].items():
        print(level,"seed",t["prepared"],"/",t["n"],"flat",t["flat_seeds"],"/",t["flat"])
        for label,f in t.items():
            if isinstance(f,dict):print(" ",label,f["pass_count"],"/",f["n"],f["max_pct"],f["center_mm"])
if __name__=="__main__":
    paths=[SIM/(s+".json") for s in sys.argv[1:]]
    out=evaluate(*paths)
    show(out)
    print(store(SIM/("score_"+paths[-1].name),out,True))
