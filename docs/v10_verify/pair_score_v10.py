"""Count a two-camera-pose combination exactly once. No pose-level oracle."""
from pair_rig_v10 import Path,OUT,ROOT,sys,sha,require,get,store,deps
sys.path.insert(0,str(Path(__file__).parent))
from bundle_score import truth,dimensions,dist
from silhouette_seed_v10 import np,geometry,unpack
import re,collections

def metrics(rows):
    result=dict(n=len(rows),both_pass_single=sum(all(z["good"] for z in r["single"]) for r in rows),
             one_pass_single=sum(any(z["good"] for z in r["single"]) for r in rows),
             n_views_ok=sum(z["good"] for r in rows for z in r["single"]))
    for name in ("instant","fused"):
        t=[r[name] for r in rows if name in r]
        result[name]=dict(n=len(t),pass_pairs=sum(v["good"] for v in t),
            over10=sum(v["max_pct"]>10. for v in t),error_pct=dist([v["max_pct"] for v in t]),
            absolute_pct=dist(np.abs([v["err_pct"] for v in t])))
    result.update(geometry_center=dist([a for r in rows for a in r.get("position",[])]),
                 convergence=sum(r.get("converged",False) for r in rows))
    return result

def run(n,h):
    require(re.fullmatch(r"duo_rig_\d{8}_\d{6}_\d{6}",n),"path")
    p=OUT/(n+".json")
    require(sha(p)==h,"altered trial")
    z=get(p)
    require(z["train_only"] and not z["physical"] and z["code"]==deps(),"wrong code")
    s=OUT/(z["single"][0]+".json")
    require(sha(s)==z["single"][1],"old run changed")
    predictions={a["key"]:a["model"] for a in get(s)["rows"]}
    labels={k:(d,g[0],m) for k,d,g,m in truth("matrix") if d>=2000}
    rows=[]
    for r in z["rows"]:
        i,j=r["keys"]
        d,kind,m=labels[i]
        depth,k2,t=labels[j]
        require(d==depth and kind==k2 and np.array_equal(m["dims"],t["dims"]),"incorrect association")
        a=dict(keys=r["keys"],z=d,kind=kind,single=[dimensions(predictions[k]["fit"][3:],m,d) for k in [i,j]])
        if r["ok"]:
            model=r["fit"]
            require(not model["field_verified"],"physical claim")
            centers=[]
            for k,scene,candidate in zip((i,j),(m,t),model["poses"]):
                require(np.allclose(np.sort(candidate[3:5]),np.sort(model["spans"][:2])) and
                        candidate[5]==model["spans"][2],"different dimensions for paired poses")
                center=geometry(np.array(candidate),unpack(predictions[k]["start"]["table"]))[0]
                centers.append(float(np.linalg.norm(center-scene["center"])))
            a.update(fused=dimensions(model["spans"],m,d),instant=dimensions(model["estimate_only"],m,d),
                   converged=model["converged"],position=centers)
        else:a["reason"]=r["reason"]
        rows.append(a)
    require(len(rows)==40 and len({k for r in rows for k in r["keys"]})==80,"missing pair")
    summary={group:metrics([r for r in rows if group in ("all",r["kind"],str(r["z"]))])
             for group in ("all","2000","3000","carton","white")}
    path=OUT/(n+"_summary.json")
    print(path.name,store(path,dict(pairs=rows,predictions=h,summary=summary,
                                    source=sha(Path(__file__)),physical=False,train_only=True),True))
    for label,m in summary.items():
        print(label,m["n"],"individual",m["n_views_ok"],"both",m["both_pass_single"],
              "quadratic",m["instant"]["pass_pairs"],"joint",m["fused"]["pass_pairs"],
              "over10",m["fused"]["over10"],"converged",m["convergence"],m["fused"]["error_pct"])
if __name__=="__main__":run(*sys.argv[1:])

