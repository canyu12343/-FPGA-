"""Compare depth and normal without exposing reference geometry to fitting."""
from band_trial import code
from train_io import ROOT,SIM,sha,Path,get,require,store,INPUT_SHA,catalog,np
from desk_band_v10 import coeff,unpack,angle
from cuboid_review_v10 import spans
from score import dimensions,refs,dist
from transfer_train import pose
from collections import Counter

def compare():
    catalog()
    original=get(SIM/"phase_a_scores.json")
    baseline=get(SIM/"cuboid_a.json")
    data={k:get(SIM/f"optical_{k}_a.json") for k in ("raw","band")}
    for name,x in data.items():
        require(x["mode"]==name and x["inputs"]==INPUT_SHA and x["sources"]==code(),"stale prediction")
        print(name,Counter(v.get("reason","ok" if "desk" in v else "missing") for v in x["data"].values()))
    rows=[]
    before={r["i"]:r for r in original["data"]}
    for k,z,key,obj in refs():
        if not obj:continue
        model=obj[0]
        axes,ctr,half,b=pose(model)
        ray=ctr/ctr[2]
        eye=model["cam"]
        x=ray[0]*eye["fx"]+eye["cx"]
        y=ray[1]*eye["fy"]+eye["cy"]
        d=-axes[2]@ray*(eye["fx"]*eye["baseline_mm"]/b)+eye["d_cx"]
        base=baseline["data"][k].get("candidate")
        table=before[k]["values"]
        dims={}
        if base:dims["base"]=dimensions(base["spans_mm"],model,z)
        for name,item in data.items():
            val=item["data"][k]
            if "table" not in val:continue
            scene=unpack(val["table"])
            n,h,_,(fx,fy,cx,cy,B,dc)=scene
            p=np.r_[(x-cx)/fx,(y-cy)/fy,1.]
            delta=coeff(scene)@p+dc-d
            shift=-np.log((n@p/h)/(axes[2]@ray/b))*100.
            table[name]=dict(angle_deg=angle(scene,(axes[2],)),bias_px=float(delta),scale_pct=float(shift))
            if base:
                q=val.get("q") if base["model"]=="profile" else val.get("transport")
                if q is not None:dims[name]=dimensions(spans(np.array(q)),model,z)
        rows.append(dict(i=k,z=z,key=key,table=table,dims=dims,model=base["model"] if base else "none"))
    stats={}
    for z in (0,500,1000,2000,3000):
        group=[r for r in rows if not z or r["z"]==z]
        t={}
        methods=("initial","raw","band")
        items=[r["table"] for r in group if r["key"][0]!="offset" and all(k in r["table"] for k in methods)]
        t["desk"]={n:dict(n=len(items),angle=dist([x[n]["angle_deg"] for x in items]),
                         bias=dist([abs(x[n]["bias_px"]) for x in items])) for n in methods}
        print(z,"desk",t["desk"])
        for kind in ("profile","desk"):
            methods=("base","raw","band")
            sub=[r["dims"] for r in group if r["model"]==kind and all(k in r["dims"] for k in methods)]
            t[kind+"_shape"]={n:dict(n=len(sub),ok=sum(x[n]["good"] for x in sub),
                    err=dist([x[n]["max_pct"] for x in sub])) for n in methods}
            print(z,kind,t[kind+"_shape"])
        stats[str(z)]=t
    return dict(train_only=True,physical=False,rows=rows,summary=stats,sources={**code(),
          "scorer":sha(Path(__file__)),"phase_scores":sha(SIM/"phase_a_scores.json"),
          **{k:sha(SIM/f"optical_{k}_a.json") for k in data}})

if __name__=="__main__":print(store(SIM/"band_a_scores.json",compare(),True))
