"""Join endpoint 3-D geometry after UI predictions have been sealed."""
from caliper_study import path,SETS,CASES,signature,sha,Path,get,require,store,argparse
from sector_score import truth,RECIPES,sequence,np


def metrics(rows):
    a=np.array(rows,dtype=float).reshape(-1,4)
    ok=a[:,1]==1
    z=a[ok,0]
    require(np.isfinite(z).all() and np.all(z>0),"invalid chord")
    def summary(u,keep):
        err=100.*abs(u[ok][keep]/z[keep]-1.)
        return dict(total=int(ok.sum()),issued=len(err),under3=int(sum(err<3.)),
           above10=int(sum(err>10.)),percent=np.percentile(err,[50,90,99]).round(5).tolist()
           if len(err) else None)
    valid=np.isfinite(a[ok,2])
    local=np.isfinite(a[ok,3])
    require(not (local&~valid).any(),"filled endpoint")
    return dict(requested=len(a),direct=summary(a[:,2],valid),
                supported=summary(a[:,2],local),local=summary(a[:,3],local))


def run(key,label):
    require(label.isalnum() and key in CASES,"case")
    root=path(key)
    src=root/("caliper_"+label+".json")
    out=root/("caliper_score_"+label+".json")
    a=get(src)
    n,m=SETS[key]
    require(a["code"]==signature() and a["development"] and not a["physical"] and
         not out.exists() and len(a["rows"])==m*n,"prediction source")
    x,y=np.array([[[t["x"],t["y"]] for t in row] for row in a["queries"]]).transpose(2,0,1)
    require(x.shape==(75,2),"schedule")
    allrows=[]
    inside=[]
    for k in range(n):
        u=get(root/("group_%02d"%k)/"summary.json")
        c=u["inputs"]["camera"]
        require(c["d_cx"]==0,"profile")
        cam=tuple(c[t] for t in ("fx","fy","cx","cy","baseline_mm"))
        f,g,cx,cy,_=cam
        rays=np.stack(((x-cx)/f,(y-cy)/g,np.ones_like(x)),axis=-1)
        cases=sequence() if key=="Hazard1" else ((t,s) for t,_,s in RECIPES[key](k))
        for i,(spec,r) in enumerate(zip(cases,u["frames"],strict=True)):
            pred=a["rows"][k*m+i]
            require((pred["k"],pred["idx"],pred["sha"])==(k,i,r["hash"]),"exposure mismatch")
            _,z,valid=truth(cam,key=="Hazard1",spec)
            dist=z[y,x]
            points=rays*dist[:,:,None]
            length=np.linalg.norm(points[:,1]-points[:,0],axis=1)
            overlap=valid[y,x].all(1)
            within=((dist>=500.)&(dist<=3000.)).all(1)
            for j,v in enumerate(pred["values"]):
                row=[float(length[j]),bool(overlap[j]),*v]
                allrows.append(row)
                if within[j]:inside.append(row)
    result=dict(all=metrics(allrows),range_z=metrics(inside))
    print(key,result["range_z"],flush=True)
    print("SCORED",store(out,dict(report=result,physical=False,source=sha(src),code=sha(Path(__file__)),
                geometry=sha(Path(__file__).with_name("sector_score.py"))),True),flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("label")
    p.add_argument("series",nargs="+",choices=list(CASES))
    a=p.parse_args()
    for key in a.series:run(key,a.label)
