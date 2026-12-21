"""Measure photometry, model updates and raw depth checks separately. Synthetic only."""
from profile_predict import signature,context,restore,folder,link,reference_pass,require,sha,get,store,m,fs,Path,time,np,em,argparse,optical_native,silhouette
from dev_pixels import WORK,stamp
from pose_bank import native


def stages(series,label,groups):
    root=folder(series)
    s=signature()
    require(series.startswith("Move") and optical_native.attach() and native.attach() and label.isalnum(),"build")
    _,_,geom,_,_,proof=context(get(root/"group_00/summary.json")["inputs"]["key"])
    require(proof["generated_in_memory"] and not proof["physically_captured"],"synthetic only")
    for n in groups:
        g=root/("group_%02d"%n)
        r=get(g/"summary.json")
        a=get(g/("profile_"+label+".json"))
        require(a["signature"]==s and a["source"]==sha(g/"summary.json") and r["inputs"]==proof,"input drift")
        frames=[restore(g,i,geom) for i in r["frames"]]
        for l,u in zip(frames,frames[1:]):link(l,u)
        data=[m.planes(f) for f in frames]
        cam=m.camera(geom)
        blank=tuple(x.astype("f") for x in data[0][:2])
        value,pack=reference_pass(data[1],cam,blank)
        fs.verify_box(value,data[1],cam)
        anchor=em.Anchor(value["box"],cam,data[1])
        desk=silhouette.Workbench((value,pack),cam)
        yield n,desk,anchor,data,a


def timed(series,label,groups):
    old_detect=silhouette.detect
    old_compute=optical_native.estimate
    old_proof=fs.depth_proof
    old_project=silhouette.direct.Frame.project
    old_equation=silhouette.equation
    def wrap(name,f):
        def marked(*args,**kwargs):
            t0=time.perf_counter()
            try:return f(*args,**kwargs)
            finally:part[name]=part.get(name,0.)+1.e3*(time.perf_counter()-t0)
        return marked
    result=[]
    for n,desk,anchor,data,proof in stages(series,label,groups):
        try:
            silhouette.detect=wrap("contours",old_detect)
            optical_native.estimate=wrap("strips",old_compute)
            fs.depth_proof=wrap("witness",old_proof)
            silhouette.direct.Frame.project=wrap("project",old_project)
            silhouette.equation=wrap("jacobian",old_equation)
            p=np.zeros(6)
            for k,d in enumerate(data[2:],2):
                ref=proof["records"][k-1]["methods"]
                part=dict(group=n,index=k)
                if not ref["edges"].get("box"):break
                t0=time.perf_counter()
                track=anchor.locate(d,p,mode="pose")
                p=track["p"]
                mid=time.perf_counter()
                val=desk.measure(d,p,use_depth=False)
                now=time.perf_counter()
                require(max(abs(np.array(val["box"]["dims"])-ref["edges"]["box"]["dims"]))<.001,"numeric drift")
                part.update(anchor=(mid-t0)*1000.,measurement=(now-mid)*1000.,total=(now-t0)*1000.,
                    lines=val["steps"])
                result.append(part)
        finally:
            silhouette.detect=old_detect
            optical_native.estimate=old_compute
            fs.depth_proof=old_proof
            silhouette.direct.Frame.project=old_project
            silhouette.equation=old_equation
        print("TIMED",n,len(result),flush=True)
    t={k:np.percentile([r[k] for r in result],[50,95]).round(3).tolist() for k in result[0] if k not in ("group","index")}
    print("STAGES",t)
    store(WORK/("stages_"+stamp()+".json"),dict(events=result,timing=t,calibrated=False,synthetic=True))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("series")
    p.add_argument("label")
    p.add_argument("--groups",nargs="+",type=int,choices=range(8),default=list(range(8)))
    a=p.parse_args()
    timed(a.series,a.label,a.groups)
