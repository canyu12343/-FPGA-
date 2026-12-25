"""Compare the live estimator with two explicitly operator-assisted pair policies.

Prediction consumes unlabelled packet images with a prescribed capture schedule.
The only correspondence is the operator's assertion of two adjacent faces.
"""
from dev_pixels import np,cv2,Path,get,store,require,sha,time
from pose_bank import native
from range_predict import restore,deps,folder
from adjacent_stream import context,FIRST,LAST,N,TOTAL
from geometry_v11 import measure as m,turn,capture_scope,burst,front_fit
import argparse

PAIRED=("stereo_panel","frontal")
SINGLE=("live_model",)


def stamp():
    home=Path(m.__file__).parent
    files=("burst.py","turn.py","front_fit.py","stationary.py","capture_scope.py","fixed_session.py")
    return {**deps(),**{p.name:sha(p) for p in (Path(__file__),native.MODULE,*[home/x for x in files])}}


def acquire(seq,geom,method):
    t=time.perf_counter()
    try:
        if method=="stereo_panel":
            burst.guard(seq,geom)
            v=turn.take(seq,geom)
        elif method=="frontal":v=front_fit.take(seq,geom)
        else:raise ValueError("method")
        out=dict(value=v)
    except m.NUMERIC as ex:out=dict(reason=str(ex)[:80])
    return dict(out,ms=1.e3*(time.perf_counter()-t))


def combine(a,b,cam):
    t=time.perf_counter()
    try:
        if "value" not in a:raise ValueError("first_"+a["reason"])
        if "value" not in b:raise ValueError("second_"+b["reason"])
        first,last=a["value"],b["value"]
        f,g=first["frame"],last["frame"]
        capture_scope.validate(f,g,f["generation"],g["generation"])
        result=turn.pair(first,last,cam,same_upright_adjacent=True)
        height=result["box"]["dims"][2]
        l,w=first["span"],last["span"]
        s=turn.vertical(first,w,cam)[1]
        other=m.geometry([l,w,height],turn.corners(first,w,height,s),cam)
        out=dict(box=result["box"],previous=other)
    except m.NUMERIC as ex:out=dict(reason=str(ex)[:100])
    return dict(out,ms=a["ms"]+b["ms"]+1.e3*(time.perf_counter()-t))


def predict(streams,geom):
    cam=m.camera(geom)
    # All timing values are CPU trials on stored synthetic inputs.
    shots={}
    for method in SINGLE:
        values=[]
        for seq in streams:
            cv2.setRNGSeed(472)
            np.random.seed(472)
            v=m.solve(seq[-1],geom,method)
            require("error" not in v or v["error"] in ("ValueError","LinAlgError"),str(v.get("error")))
            values.append(dict(box=v.get("box"),reason=v.get("reason"),ms=v.get("ms")))
        shots[method]=dict(views=values)
    for method in PAIRED:
        values=[acquire(seq,geom,method) for seq in streams]
        shots[method]=dict(views=values,pair=combine(*values,cam))
    return dict(shots=shots,endpoints=[m.identity(v[-1]) for v in streams])


def group(root,i):return root/("group_%02d"%i)
def output(root,label,i):return root/("front_%s_%02d.json"%(label,i))


def run(name,label,indices):
    require(name.startswith("Front") and label.isalnum() and native.attach(),"series")
    root=folder(name)
    b=get(group(root,indices[0])/"summary.json")
    _,_,geom,_,_,proof=context(b["inputs"]["key"])
    require(proof["generated_in_memory"] and not proof["physically_captured"],"synthetic only")
    source=stamp()
    for i in indices:
        src=group(root,i)
        report=src/"summary.json"
        sig=sha(report)
        data=get(report)
        require(data["inputs"]==proof and data["k"]==i and len(data["frames"])==N and
                all(sha(src/r["pixels"])==r["hash"] for r in data["frames"]),"source")
        path=output(root,label,i)
        if path.exists():
            old=get(path)
            require(old["input"]==sig and old["signature"]==source,"sealed result changed")
            continue
        streams=[[restore(src,r,geom) for r in data["frames"][end-7:end+1]] for end in (FIRST,LAST)]
        print("RUN",i,flush=True)
        vals=predict(streams,geom)
        require(stamp()==source and sha(report)==sig,"change during solve")
        digest=store(path,dict(vals,synthetic=True,signature=source,input=sig))
        print("SEALED",i,digest,flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("name")
    p.add_argument("label")
    p.add_argument("--groups",nargs="+",type=int,choices=range(TOTAL),default=list(range(TOTAL)))
    a=p.parse_args()
    run(a.name,a.label,a.groups)
