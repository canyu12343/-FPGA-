"""Post-hoc diagnostics only. All pose and camera quantities are outputs, never inputs."""
from train_io import (ROOT,SIM,Path,sha,store,get,require,catalog,np)
from score import refs
from cuboid_trial import pins
from radiance_trial import proposals
from transfer_train import pose
def analyze():
    p=SIM/"cuboid_a.json"
    m=get(p)
    require(m["sources"]==pins() and m["train_only"],"unsealed")
    scores=get(SIM/"cuboid_a_scores.json")
    require(scores["source"]==sha(p),"score mismatch")
    info={r["i"]:r for r in scores["data"]}
    table=dict(proposals())
    rows=[]
    for k,z,key,obj in refs():
        res=m["data"][k]
        if not obj or res["state"]!="diagnostic":continue
        model,trace=obj
        source=res["candidate"]["source"]
        v=res["candidate"]
        sc=table[k][source]
        eye=model["cam"]
        ctr=np.array(model["center"])
        n,_,half,b=pose(model)
        reference=n[-1]
        c=np.asarray(v["xyz_mm"])
        center_scale=100.*np.log(c[2]/ctr[2])
        errors=info[k]["v10"]["err_pct"]
        angular=100.*np.log1p(np.array(errors)/100.)-center_scale*np.array([1.,1.,1.,3.])
        row=dict(i=k,key=key,z=z,method=v["model"],scale=center_scale,
                 center_offset=(c-ctr).tolist(),lwhv=errors,angular_only=angular.tolist(),
                 accepted="extra" in info[k],registered="sigma_px" in sc["desk"])
        for name in ("initial_table","table"):
            d=sc[name]
            nn=np.array(d["n"])
            height=d["b"]
            fx,fy,cx,cy,base,dc=d["cam"]
            uv=ctr[:2]/ctr[2]*[eye["fx"],eye["fy"]]+[eye["cx"],eye["cy"]]
            ray=np.r_[(uv-[cx,cy])/[fx,fy],1.]
            r0=ctr/ctr[2]
            true=-reference@r0*eye["fx"]*eye["baseline_mm"]/b+eye["d_cx"]
            pred=-nn@ray*fx*base/height+dc
            row[name]=dict(disparity_bias_px=float(pred-true),
                angle_deg=float(np.degrees(np.arccos(np.clip(nn@reference,-1.,1.)))),
                ray_scale_pct=float(100.*np.log((height/(nn@ray))/(b/(reference@r0)))))
        rows.append(row)
    return dict(source=sha(p),physical=False,train_only=True,posthoc=True,data=rows)
if __name__=="__main__":
    result=analyze()
    print(store(SIM/"pose_bias_a.json",result,True))
    for method in ("profile","desk"):
        for z in (500,1000,2000,3000):
            a=[r for r in result["data"] if r["method"]==method and r["z"]==z and r["key"][0]!="offset"]
            if not a:continue
            s=np.array([[r["initial_table"]["disparity_bias_px"],r["table"]["disparity_bias_px"],
                         r["table"]["angle_deg"],r["table"]["ray_scale_pct"],r["scale"],r["lwhv"][3],
                         *r["angular_only"]]for r in a])
            print(method,z,len(a),np.round(np.median(s,0),3),"abs",np.round(np.median(abs(s),0),3))
