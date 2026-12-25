"""Score-free comparison of methods on the exact same reconstructed sensor fields."""
from range_predict import deps,restore,folder,require,sha,store,get,Path,np,cv2,m,argparse,time
from cap_observation import ribbon
from pitch_stream import context

METHODS=("hardware_gate","joint_H","v7","rigid","live_model","panels","anchored")

def versions():
    base=Path(m.__file__).parent
    return {**deps(),**{p.name:sha(p) for p in (Path(__file__),*[base/q for q in
            ("ribbon.py","hull.py","fixed_session.py")])}}

def run(series,tag):
    require(series.startswith("Pitch") and tag.isalnum(),"pitch tag")
    root=folder(series)
    k=versions()
    _,_,geom,_,_,proof=context(get(root/"group_00"/"summary.json")["inputs"]["key"])
    cam=m.camera(geom)
    require(proof["generated_in_memory"] and not proof["physically_captured"],"synthetic only")
    for i in range(6):
        g=root/("group_%02d"%i)
        path=g/"summary.json"
        out=g/("methods_"+tag+".json")
        if out.exists():
            rec=get(out)
            require(rec["code"]==k and rec["source"]==sha(path),"changed files")
            continue
        a=get(path)
        require(a["inputs"]==proof and len(a["frames"])==10,"group")
        estimates=[]
        for r in a["frames"]:
            frame=restore(g,r,geom)
            data=m.planes(frame)
            all_methods={}
            for name in METHODS:
                cv2.setRNGSeed(472)
                np.random.seed(472)
                v=m.solve(frame,geom,name,data)
                all_methods[name]=dict(box=v.get("box"),dims=v.get("dims"),
                    reason=v.get("reason"),ms=v["ms"],found=v.get("surface",{}).get("found",False))
            try:
                proposal=geom.check(frame)["proposal"]
                cap=ribbon.detect(data,cam,proposal)
            except m.NUMERIC as e:cap=dict(reason=str(e)[:70],status="failed",tests=[])
            estimates.append(dict(h=r["hash"],single=all_methods,cap=cap))
            print(i,len(estimates),cap["status"],flush=True)
        require(k==versions(),"solver changed")
        print(store(out,dict(source=sha(path),code=k,records=estimates,synthetic=True),True))

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("series")
    p.add_argument("label")
    a=p.parse_args()
    run(a.series,a.label)
