"""Compare shape inheritance and unconstrained fits with the same measured initialization."""
from motion_predict import (context,restore,folder,link,reference_pass,require,sha,get,store,stamp,m,fs,
                       Path,time,np,em,argparse)
from geometry_v11 import silhouette,optical_native
from burst_predict import stamp as prior


def signature():
    return dict(source=stamp(),inputs=prior(),fit=sha(Path(silhouette.__file__)),driver=sha(Path(__file__)),
        optics=sha(Path(optical_native.__file__)),native=sha(optical_native.SOURCE),
        kernel=sha(optical_native.MODULE))


def project(g,geom,proof):
    a=get(g/"summary.json")
    require(a["inputs"]==proof and len(a["frames"])==10,"source")
    prior=restore(g,a["frames"][0],geom)
    blank=tuple(x.astype("f") for x in m.planes(prior)[:2])
    cam=m.camera(geom)
    records=[]
    anchor=desk=p=None
    stop=None
    for i,row in enumerate(a["frames"][1:],1):
        f=restore(g,row,geom)
        link(prior,f)
        prior=f
        data=m.planes(f)
        init=time.perf_counter()
        track=None
        if not stop:
            try:
                if i==1:
                    val,pack=reference_pass(data,cam,blank)
                    if not val.get("box"):raise ValueError(val.get("reason") or "no_seed")
                    fs.verify_box(val,data,cam)
                    anchor=em.Anchor(val["box"],cam,data)
                    desk=silhouette.Workbench((val,pack),cam)
                    track=dict(box=val["box"],seed=True)
                    p=np.zeros(6)
                else:
                    track=anchor.locate(data,p,mode="pose")
                    p=track["p"]
            except m.NUMERIC as exc:
                stop=i
                track=dict(reason=str(exc)[:100])
        else:
            track=dict(reason="lost",after=stop)
        dt=(time.perf_counter()-init)*1000
        values={"inherited":dict(track,ms=dt)}
        for k,depth in (("edges",False),("depth",True)):
            if stop or i==1:values[k]=values["inherited"];continue
            try:
                t0=time.perf_counter()
                val=desk.measure(data,p,use_depth=depth)
            except m.NUMERIC as exc:val=dict(reason=str(exc)[:100])
            values[k]=dict(val,ms=dt+1.e3*(time.perf_counter()-t0))
        records.append(dict(i=i,source=row["hash"],frame=m.identity(f),methods=values))
    return dict(records=records,cam=cam,source=sha(g/"summary.json"))


def run(tag,label):
    require(tag.startswith("Move") and label.isalnum() and optical_native.attach(),"source")
    root=folder(tag)
    _,_,geom,_,_,proof=context(get(root/"group_00/summary.json")["inputs"]["key"])
    require(proof["generated_in_memory"] and not proof["physically_captured"],"synthetic only")
    version=signature()
    for j in range(8):
        g=root/("group_%02d"%j)
        dst=g/("profile_"+label+".json")
        if dst.exists():
            v=get(dst)
            require(v["signature"]==version and v["source"]==sha(g/"summary.json"),"replay mismatch")
            continue
        t=project(g,geom,proof)
        require(signature()==version,"changed kernel")
        print("SEALED",j,store(dst,dict(t,signature=version,synthetic=True)),flush=True)


if __name__=="__main__":
    c=argparse.ArgumentParser()
    c.add_argument("series")
    c.add_argument("label")
    a=c.parse_args()
    run(a.series,a.label)
