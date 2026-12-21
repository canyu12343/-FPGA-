"""No empty-desk comparison. Seal both series before opening generated labels."""
from motion_predict import (np,Path,sha,get,store,require,stamp,m,time,folder,
                            argparse,context,restore,link,fs,em)
from range_predict import identity,deps
from geometry_v11 import in_frame_fit as solver,table_native,direct_box

ROUTES=("table","table_depth","body")
ORIGINS=("rigid","fixed")


def sources():
    h=Path(solver.__file__).parent
    files=[Path(__file__),table_native.MODULE,
           *(h/v for v in ("in_frame_fit.py","table_native.py","silhouette.py","optical_table.cpp"))]
    return {**stamp(),**{p.name:sha(p) for p in files}}


class Restart:
    """Each method stops individually on a failure. Never skip a problem exposure."""
    def __init__(self,route,source):
        self.route,self.source=route,source
        self.anchor=self.state=self.ended=None

    def step(self,data,cam,i,base):
        if self.ended is not None:return dict(reason="lost",after=self.ended)
        t=time.perf_counter()
        try:
            if self.anchor is None:
                box=base[self.source].get("box")
                if not box:raise ValueError("no_seed")
                fs.depth_proof(box,data,cam)
                self.anchor=em.Anchor(box,cam,data)
                result=dict(box=box,seed=True)
            else:
                xi=self.anchor.locate(data,self.state,mode="pose")
                self.state=xi["p"]
                result=solver.fit(data,self.anchor.frame,self.state,self.route)
                result["pose_steps"]=xi["steps"]
        except m.NUMERIC as e:
            self.ended=i
            result=dict(reason=str(e)[:80])
        return dict(result,ms=(time.perf_counter()-t)*1.e3)


def refine(data,cam,estimate,route):
    t=time.perf_counter()
    try:
        box=estimate.get("box")
        if not box:raise ValueError("no_seed")
        fs.depth_proof(box,data,cam)
        result=solver.fit(data,direct_box.Frame(box,cam),np.zeros(6),route)
    except m.NUMERIC as e:
        result=dict(reason=str(e)[:80])
    return dict(result,ms=1.e3*(time.perf_counter()-t))


def run_group(g,fmt,proof,label,moving):
    path=g/"summary.json"
    v=get(path)
    require(v["inputs"]==proof and len(v["frames"])==10,"incorrect exposures")
    ref=g/(("track_" if moving else "predictions_")+label+".json")
    report=get(ref)
    if moving:
        require(report["synthetic"] and report["source"]==sha(path) and
                report["versions"]==stamp(),"motion changed")
        prior=report["records"]
    else:
        require(report["synthetic"] and report["provenance"]==sha(path) and
                report["code"]==deps(),"cold inputs changed")
        prior=report["results"]
    cam=m.camera(fmt)
    output=[]
    tracks={s+"_"+k:Restart(k,s) for k in ROUTES for s in ORIGINS}
    prev=None
    for j,row in enumerate(v["frames"]):
        f=restore(g,row,fmt)
        if moving and j:
            link(prev,f)
        prev=f
        if moving and not j:continue
        data=m.planes(f)
        sample=prior[j-int(moving)]
        require(row["hash"]==sample["source"],"mismatched sequence")
        if moving:require(m.identity(f)==sample["identity"],"wrong track")
        base=sample["estimates"]
        if moving:
            est={k:t.step(data,cam,j,base) for k,t in tracks.items()}
        else:
            est={k:refine(data,cam,base["live_model"],k) for k in ROUTES}
        output.append(dict(j=j,values=est,id=m.identity(f),hash=row["hash"]))
    return dict(frames=output,cam=cam,source=sha(path),previous=sha(ref))


def predict(label,run,moving,stationary):
    require(label.isalnum() and run.isalnum() and moving.startswith("Move") and
            stationary.startswith("Range") and table_native.attach(),"experiment")
    frozen=sources()
    for tracking,key in ((True,moving),(False,stationary)):
        path=folder(key)
        ident=context if tracking else identity
        _,_,fmt,_,_,proof=ident(get(path/"group_00/summary.json")["inputs"]["key"])
        require(proof["generated_in_memory"] and not proof["physically_captured"],"rendered only")
        groups=[]
        for j in range(8):
            print("GROUP",key,j,flush=True)
            groups.append(run_group(path/("group_%02d"%j),fmt,proof,label,tracking))
        require(sources()==frozen,"modified sources")
        dest=path/("in_frame_predict_"+run+".json")
        print("SEALED",key,store(dest,dict(groups=groups,synthetic=True,inputs=label,
                 versions=frozen,moving=tracking)),flush=True)


def arguments():
    cli=argparse.ArgumentParser()
    cli.add_argument("label")
    cli.add_argument("run")
    cli.add_argument("--moving",default="Move1")
    cli.add_argument("--stationary",default="Range1")
    return vars(cli.parse_args())


if __name__=="__main__":predict(**arguments())
