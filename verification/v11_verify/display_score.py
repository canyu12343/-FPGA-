"""Score local preview measurements on the full binocular field including all box boundaries."""
from display_predict import (path,source,signature,SETS,Path,get,store,sha,require,np,argparse,
                             dest,select,digest,METHODS,BLANK)
from sector_score import truth,sequence,RECIPES


def score(key,label):
    f=dest(key,label)
    v=get(f)
    require(not v["physical"] and v["code"]==signature()|{"display_predict.py":
               sha(Path(__file__).with_name("display_predict.py"))},"source drift")
    n,m=SETS[key]
    sums=np.zeros((len(METHODS),5),float)
    rays=0
    observations=[]
    require(len(v["inputs"])==n,"incomplete")
    for j,b in enumerate(v["inputs"]):
        d=path(key)/("group_%02d"%j)
        file=d/"summary.json"
        g=get(file)
        require(sha(file)==b["origin"] and len(g["frames"])==m,"source")
        p=g["inputs"]["camera"]
        require(p["d_cx"]==0.,"zero offset profile")
        cam=tuple(p[k] for k in ("fx","fy","cx","cy","baseline_mm"))
        specs=sequence() if key=="Hazard1" else ((t,a) for t,_,a in RECIPES[key](j))
        for r,pred,spec in zip(g["frames"],b["rows"],specs,strict=True):
            require(r["seq"]==pred["i"] and r["hash"]==pred["source"],"frame")
            _,z,visible=truth(cam,key=="Hazard1",spec)
            target=cam[0]*cam[-1]/z
            rays+=int(visible.sum())
            base=np.moveaxis(target.reshape(240,2,320,2),(1,3),(0,1)).reshape(4,240,320)
            field=np.moveaxis(visible.reshape(240,2,320,2),(1,3),(0,1)).reshape(4,240,320)
            record={}
            for i,(name,a) in enumerate(zip(METHODS,select(source(d,r)),strict=True)):
                require(pred["coded"][name]==digest(a),"mutated selector")
                ok=field&(a!=BLANK)
                delta=np.abs(a/64.-base)
                row=[int(ok.sum()),int(np.count_nonzero(ok&(delta>1.))),
                     int(np.count_nonzero(ok&(delta>4.))),float(np.sum(delta,where=ok)),int((a!=BLANK).sum())]
                sums[i]+=row
                record[name]=row
            observations.append(record)
    report={}
    for name,(valid,bad,out,total,shown) in zip(METHODS,sums,strict=True):
        result=dict(coverage=100.*valid/rays,bad1=100.*bad/max(1.,valid),bad4=100.*out/max(1.,valid),
                 mae=total/max(1.,valid),visible_cells=100.*shown/(n*m*76800),good_on_all=100.*(valid-bad)/rays)
        print(key,name,*[round(x,4) for x in result.values()])
        report[name]=result
    print("SCORED",store(path(key)/("display_score_"+label+".json"),dict(source=sha(f),rays=rays,
          scorer=sha(Path(__file__)),physical=False,results=report,rows=observations),True))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("label")
    p.add_argument("groups",nargs="+",choices=list(SETS))
    a=p.parse_args()
    for key in a.groups:score(key,a.label)
