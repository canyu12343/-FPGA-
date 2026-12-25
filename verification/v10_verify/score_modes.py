"""Analytic target reconstruction AFTER inference on the Parcel3D TRAIN matrix."""
from paired_modes import roster,PACK,pin
from train_io import ROOT,Path,SIM,sha,get,store,require,np
from score import dimensions,dist
from location_score import summary
from camera_eval import reference,location
from desk_band_v10 import angle,unpack
from transfer_train import pose

def ground(t):
    c=t["cam"]
    center=t["z"]*np.array([t["du"]/c["fx"],t["dv"]/c["fy"],1.])
    return dict(t,center=center.tolist(),tilt=t["pitch"],roll=0.)

def group(rows):
    s=summary(rows)
    for n in ("old_dims","new_dims","retained"):
        m=[r[n] for r in rows if n in r]
        s[n]=dict(n=len(m),ok=sum(t["good"] for t in m),max_error_pct=dist([v["max_pct"] for v in m]),
                  absolute_pct=dist(abs(np.array([v["err_pct"] for v in m]))))
    x=[r for r in rows if "initial_deg" in r]
    s["angle_deg"]={h:dist([r[h] for r in x]) for h in ("initial_deg","alt_deg")}
    return s

def score(file):
    pred=get(file)
    require(pred["sources"]==pin() and pred["train_only"] and not pred["physical"],"different estimator")
    plan=get(PACK/"design.json")["training"]
    rows=[]
    for item in roster():
        truth=ground(plan[item["index"]])
        record=pred["entries"][item["file"]]
        require(record["sha"]==item["sha256"],"unbound truth")
        v=record["result"]
        z=truth["z"]
        p=v["position"]
        a=v["old"]
        b=dict(found=p["found"],reason="not_located",**p.get("position",{}))
        _,_,_,ref,box=reference(truth)
        m=dict(positive=True,z=z,group=item["group"],i=item["index"],shape=record["shape"],route=p["route"],
               previous=location(a,ref,box),now=location(b,ref,box))
        if "initial" in v:m["old_dims"]=dimensions(v["initial"],truth,z)
        shape=v["shape"]
        if shape["state"]=="v9_retained":m["new_dims"]=m["retained"]=dimensions(shape["station"]["dimensions_mm"],truth,z)
        elif "candidate" in shape:m["new_dims"]=dimensions(shape["candidate"]["spans_mm"],truth,z)
        if "base" in v:
            orientation=(pose(truth)[0][2],)
            m["initial_deg"]=angle(unpack(v["base"]),orientation)
            m["alt_deg"]=angle(unpack(v["table"]),orientation)
        rows.append(m)
    require(len(rows)==160,"missing matrix")
    sets={"all":rows,"720p":[t for t in rows if t["shape"]==[720,1280]],"VGA":[t for t in rows if t["shape"]==[480,640]]}
    require(len(sets["VGA"])==len(sets["720p"])==80,"wrong resolution")
    sets.update({str(z):[r for r in rows if r["z"]==z] for z in (500,1000,2000,3000)})
    sets.update({str(z):[r for r in rows if r["group"]==z] for z in ("carton","white")})
    s={n:group(t) for n,t in sets.items()}
    for name,u in s.items():
        print(name,u["n"],"location",*[(u[g]["localized"],u[g]["xyz_mm"]) for g in ("previous","now")],
              "dimensions",*[(u[g]["ok"],u[g]["n"]) for g in ("old_dims","new_dims","retained")])
    return dict(train_only=True,physical=False,input=sha(file),scorer=sha(Path(__file__)),stats=s,rows=rows)
if __name__=="__main__":print(store(SIM/"modes_a_scores.json",score(SIM/"modes_a.json"),True))
