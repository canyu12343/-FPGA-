"""Join complete sealed geometry predictions with camera-ray references last."""
from rtl_geometry_v10 import (load,one,digest,sha,Path,sys,np,OUT,ROOT,require,
                              store,get,encode,verify_measurements,hashlib)
from paired_core_geometry import load_reference,pairs
from topology_trial import quality,match
from camera_eval import reference,location
from bundle_score import truth,dist
from policy_score import geometry
from udp_contest_v9 import reliable
from collections import Counter
from mesh_topology_v10 import checks
from location_score import summary
from guard_score import compare

def position(p):
    return dict(found=p["found"],reason=p.get("reason","not_located"),**p.get("position",{}))

def evaluate(row,samples,cam,folder,m,visible):
    l,r,q,c=samples
    g=row["geometry"]
    require(digest(samples)==g["raw"] and m["cam"]==cam,"wrong sensor evidence")
    path=folder/f"mesh_{row['seq']:03d}.npz"
    require(sha(path)==row["arrays"],"changed points")
    with np.load(path,allow_pickle=False) as pack:
        v,w,mask,ids=[pack[k] for k in ("v","w","strict","ids")]
    require(len(v)==g["n"] and int(mask.sum())==g["strict"] and len(ids)==g["faces"] and
            bool(len(w))==g["weighted"],"bad count")
    if len(v):verify_measurements(v,l,q,c,cam)
    if len(w):
        require(abs(w.sum()-1.)<1e-7 and w.min()>=0 and
                np.allclose(w@v["xyz"].astype(float),g["position"]["position"]["xyz_mm"],atol=1e-5,rtol=8.e-8),"bad centroid")
    mesh=v[mask]
    checks(mesh,ids,l.shape)
    require(hashlib.sha256(encode(mesh,ids)).hexdigest()==g["ply"],"mesh changed")
    x,y,d,ref,bb=visible
    result=dict(ms=row["ms"],previous=location(g["previous"],ref,bb),
                fast=location(position(g["fast"]),ref,bb),now=location(position(g["position"]),ref,bb),
                topology=quality(mesh,ids,match(mesh,m,visible,1280) if len(mesh) else None),
                weighted=g["weighted"],n=g["n"],strict=g["strict"],branch=g["branch"],
                route=g["position"]["route"],guard=g["guarded"]["state"],positive=True)
    trusted=reliable(q,c)[y,x]
    delta=abs(q[y,x][trusted].astype(float)/64.-d[trusted])
    result["depth"]=dict(rays=len(x),trusted=int(trusted.sum()),mae=float(delta.mean()) if len(delta) else None,
                         over_quarter=int(np.sum(delta>.25)))
    for k in ("guarded","reviewed"):
        h=g[k]
        require(not h["field_verified"],"false field claim")
        if h["state"]!="unresolved":result[k]=geometry(h,m,int(m["z"]))
    if result["guard"]=="v9_retained":
        require(result["guarded"]==result["reviewed"],"station decision replaced")
        result["retained"]=result["guarded"]
    return result

def stats(rows):
    a=summary(rows)
    a["preview"]=summary([dict(r,now=r["fast"]) for r in rows])["now"]
    pairs=[dict(box=True,**{new:r[old] for old,new in (
                ("guarded","previous"),("reviewed","now"),("retained","retained")) if old in r}) for r in rows]
    a["shape"]=compare(pairs)
    del a["shape"]["raw"]
    a["depth"]={s:sum(r["depth"][s] for r in rows) for s in ("rays","trusted","over_quarter")}
    a["depth"]["mae_px"]=dist([r["depth"]["mae"] for r in rows if r["depth"]["mae"] is not None])
    a["shape"]["absolute_pct"]={key:dist([np.abs(r[key]["err_pct"]) for r in rows if key in r])
                                  for key in ("guarded","reviewed")}
    a["ms"]={k:dist([r["ms"][k] for r in rows]) for k in ("preview","geometry","total")}
    a["topology"]={k:sum(r["topology"][k] for r in rows) for k in rows[0]["topology"]}
    a["topology"].update(measured=sum(r["n"] for r in rows),strict=sum(r["strict"] for r in rows),
                        scenes=sum(r["topology"]["triangles"]>0 for r in rows))
    return a

def summarize(rows):
    data={key:stats([r[key] for r in rows]) for key in ("model","rtl")}
    comp=Counter()
    for r in rows:comp.update(r["codes"])
    shifts={}
    for key in ("guarded","reviewed","retained"):
        old=[r["model"].get(key,{}).get("good",False) for r in rows]
        new=[r["rtl"].get(key,{}).get("good",False) for r in rows]
        shifts[key]=dict(gain=sum(b and not a for a,b in zip(old,new)),loss=sum(a and not b for a,b in zip(old,new)))
    return dict(data,transitions=shifts,pixels=dict(comp),
                pristine_ccl=dict(error=sum(r["ccl"]["error"] for r in rows),
                                  found=sum(r["ccl"]["found"] for r in rows),
                                  localized=sum(r["ccl"]["localized"] for r in rows)))

def score(trial,base):
    d,folder,idx,rows=load(trial)
    prior_dir,prior=load_reference(base)
    pin=get(OUT/(d.name+".json"))["samples"]
    info={k:(z,group,m) for k,z,group,m in truth("matrix") if z>=2000}
    outcomes=[]
    for k,src,std,cam in pairs():
        if std[0].shape!=(720,1280):continue
        j=len(outcomes)
        r=idx["rows"][j]
        sensor,cam0=one(d,idx,pin[j])
        require(k==r["key"] and src==r["src"]==prior[k]["source"] and cam==cam0 and j+1==prior[k]["seq"],
                "source ordering")
        z,group,m=info[k]
        visible=reference(m)
        frame=pin[j]["locator"]
        found=bool(frame["valid"] and not frame["error"] and frame["mask"]&1)
        native=location(dict(found=found,reason="absent",box=[frame[k] for k in ("x0","y0","x1","y1")],
                         xyz_mm=[frame[k] for k in ("X","Y","Z")]),*visible[-2:])
        qa,ca=std[2:]
        qb,cb=sensor[2:]
        x,y=visible[:2]
        both=reliable(qa,ca)&reliable(qb,cb)
        delta=np.abs(qa.astype("i")-qb)
        codes=dict(total=qa.size,same_q=int((qa==qb).sum()),same_c=int((ca==cb).sum()),both=int(both.sum()),
                   sum_abs_q=int(delta[both].sum()),changed_on_object=int((delta[y,x]!=0).sum()),
                   projected=len(x),above_quarter=int((both&(delta>16)).sum()))
        rec=dict(i=k,seq=j+1,z=z,material=group[0],codes=codes,ccl=dict(native,error=frame["error"]),
                 model=evaluate(prior[k],std,cam,prior_dir,m,visible),rtl=evaluate(rows[j],sensor,cam,folder,m,visible))
        outcomes.append(rec)
    require(len(outcomes)==80 and set(r["i"] for r in outcomes)==set(info),"TRAIN count")
    controls=[]
    for r in rows[80:82]:
        g=r["geometry"]
        controls.append(dict(seq=r["seq"],found=g["position"]["found"],shape=g["guarded"]["state"],points=g["n"]))
    require(all(not o["found"] and o["shape"]=="unresolved" and o["points"]==0 for o in controls),"blank regression")
    groups={"all":outcomes}
    for k in (2000,3000,"carton","white"):groups[str(k)]=[r for r in outcomes if k in (r["z"],r["material"])]
    totals={k:summarize(s) for k,s in groups.items()}
    path=OUT/(trial+".json")
    payload=dict(train_only=True,physical=False,board=False,trial=trial,base=base,run=d.name,
        prediction=sha(folder/"index.json"),original=sha(prior_dir/"index.json"),control=controls,
        receipt=sha(OUT/(d.name+".json")),scorer=sha(Path(__file__)),summary=totals,rows=outcomes)
    print(path,store(path,payload,True))
    for k,t in totals.items():
        a=t["rtl"]
        print(k,t["pristine_ccl"],a["previous"]["within10"],a["preview"]["within10"],a["now"],
              a["shape"]["previous"]["ok"],a["shape"]["now"]["ok"],t["transitions"])
if __name__=="__main__":score(*sys.argv[1:])
