"""Phase, dense registration and geometric table fits on one shared set of TRAIN poses."""
from train_io import ROOT,SIM,sha,Path,get,require,store,INPUT_SHA,catalog,image,np
from radiance_trial import proposals
from cuboid_trial import pins
from support_phase_v10 import alternatives,unpack,angle,coeff
from score import refs,dist
from time import perf_counter
import sys
METHODS=("initial","registered","q6_balanced","q6_phase","dense")
def deps():
    files=[Path(__file__),SIM/"cuboid_a.json",ROOT/"software/host_pc/support_phase_v10.py",ROOT/"software/host_pc/distributed_desk_v9.py"]
    return {**pins(),**{p.name:sha(p) for p in files}}

def predict():
    start=perf_counter()
    m=get(SIM/"cuboid_a.json")
    inputs,_=catalog()
    pinned=deps()
    require(m["sources"]==pins(),"modified geometry")
    out={}
    for k,s in proposals():
        item=m["data"][k]
        name=item.get("candidate",{}).get("source") or next((n for n in ("observed","outline") if n in s),None)
        if name:
            t=s[name]
            l,r,q,c=image(inputs[k]["raw"])
            a=alternatives((l,r),q,c,t)
            a["initial"]=dict(table=t["initial_table"])
            if "sigma_px" in t["desk"]:a["registered"]=dict(table=t["table"],info=t["desk"])
            out[k]=dict(which=name,variants=a)
        else:out[k]={}
        if len(out)%50==0:print(len(out),round(perf_counter()-start,1),flush=True)
    require(len(out)==572 and deps()==pinned,"changed observations")
    return dict(sha=INPUT_SHA,sources=pinned,physical=False,train_only=True,data=out)

def evaluate(path):
    from transfer_train import pose
    m=get(path)
    require(m["sources"]==deps() and m["sha"]==INPUT_SHA and not m["physical"] and m["train_only"],"unverified")
    out=[]
    for k,z,key,obj in refs():
        if not obj:continue
        model,_=obj
        opt=m["data"][k].get("variants",{})
        axes,ctr,half,b=pose(model)
        ray=ctr/ctr[2]
        eye=model["cam"]
        x=ray[0]*eye["fx"]+eye["cx"]
        y=ray[1]*eye["fy"]+eye["cy"]
        d=-axes[2]@ray*(eye["fx"]*eye["baseline_mm"]/b)+eye["d_cx"]
        values={}
        for method in METHODS:
            v=opt.get(method,{})
            if "table" not in v:continue
            scene=unpack(v["table"])
            n,h,_,(fx,fy,cx,cy,B,dc)=scene
            p=np.r_[(x-cx)/fx,(y-cy)/fy,1.]
            delta=coeff(scene)@p+dc-d
            shift=-np.log((n@p/h)/(axes[2]@ray/b))*100.
            values[method]=dict(angle_deg=angle(scene,(axes[2],)),bias_px=float(delta),scale_pct=float(shift))
        out.append(dict(i=k,z=z,key=key,values=values))
    summary={}
    for z in (0,500,1000,2000,3000):
        group=[v["values"] for v in out if (not z or v["z"]==z) and v["key"][0]!="offset"]
        same=[g for g in group if len(g)==len(METHODS)]
        stats={name:dict(n=sum(name in g for g in group),matched=len(same),
                         **{x:dist([abs(g[name][x]) for g in same]) for x in ("angle_deg","bias_px","scale_pct")})
               for name in METHODS}
        print(z,len(group),len(same),[(v["angle_deg"],v["bias_px"]) for v in stats.values()])
        summary[str(z)]=stats
    return dict(sha=sha(path),data=out,stats=summary,physical=False,train_only=True)
if __name__=="__main__":
    path=SIM/"phase_a.json"
    if "--score" not in sys.argv:print(store(path,predict(),True))
    print(store(SIM/"phase_a_scores.json",evaluate(path),True))
