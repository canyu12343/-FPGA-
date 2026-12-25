"""Follow two independent cold starts through one stream. No dimensional labels."""
from pose_bank import (np,cv2,Path,time,WORK,sha,get,store,require,versions,measure as m,native,argparse)
from range_predict import folder,restore,deps,reference_pass
from motion_stream import context
from geometry_v11 import edge_motion as em, fixed_session as fs, reference
from udp_contest_v9 import CLOCK
from collections import Counter


def stamp():
    h=Path(em.__file__).parent
    return {**deps(),**{p.name:sha(p) for p in (Path(__file__),Path(em.__file__),native.MODULE,h/"direct_box.py",h/"fixed_session.py")}}


def single(data,cam,blank):
    """Re-estimate pose and all dimensions independently, for comparison."""
    start=time.perf_counter()
    cv2.setRNGSeed(472)
    np.random.seed(472)
    try:out=m.rigid(data,cam)
    except m.NUMERIC as e:out=dict(reason=str(e))
    values={"rigid":dict(box=out.get("box"),reason=out.get("reason"),ms=1.e3*(time.perf_counter()-start))}
    ref,_=reference_pass(data,cam,blank)
    try:
        if not ref.get("box"):raise ValueError(ref.get("reason") or "no_shape")
        fs.verify_box(ref,data,cam)
        values["fixed"]=dict(box=ref["box"],ms=ref["ms"])
    except m.NUMERIC as e:values["fixed"]=dict(reason=str(e),ms=ref["ms"])
    return values


def link(a,b):
    dt=(b["certificate"]["tick"]-a["certificate"]["tick"])&0xffffffffffffffff
    require(CLOCK*.025<dt<CLOCK*.045 and ((b["frame_id"]-a["frame_id"])&0xffffffff)==1 and
        all(a[k]==b[k] for k in ("calib_id","cfg_epoch","width","height","generation","flags")),"discontinuity")


class Track:
    """Do not restart this track. Evaluate resets separately from cold starts."""
    def __init__(self,source,mode):
        self.source,self.mode=source,mode
        self.anchor=self.p=None
        self.failed=None

    def step(self,k,cold,data,cam):
        if self.failed:return dict(reason="lost",after=self.failed)
        t=time.perf_counter()
        try:
            if not self.anchor:
                trial=cold[self.source]
                box=trial.get("box")
                if not box:raise ValueError("not_initialized")
                fs.depth_proof(box,data,cam)
                self.anchor=em.Anchor(box,cam,data)
                result=dict(box=box,seed=True)
            else:
                result=self.anchor.locate(data,self.p,mode=self.mode)
                self.p=result["p"]
        except m.NUMERIC as e:
            self.failed=k
            result=dict(reason=str(e)[:80])
        return dict(result,ms=1.e3*(time.perf_counter()-t))


def process(g,geom,proof):
    path=g/"summary.json"
    u=get(path)
    require(u["inputs"]==proof and len(u["frames"])==10,"incorrect replay")
    # The acquisition protocol always starts with one intentionally empty
    # reference. No scene indication is consumed for any subsequent frame.
    initial,others=u["frames"][0],u["frames"][1:]
    prior=restore(g,initial,geom)
    cam=m.camera(geom)
    blank=tuple(z.astype("f") for z in m.planes(prior)[:2])
    tasks={s+"_"+k:Track(s,k) for s in ("rigid","fixed") for k in ("pose","free")}
    records=[]
    for i,row in enumerate(others):
        f=restore(g,row,geom)
        link(prior,f)
        prior=f
        data=m.planes(f)
        base=single(data,cam,blank)
        values={**base,**{k:t.step(i+1,base,data,cam) for k,t in tasks.items()}}
        records.append(dict(source=row["hash"],identity=m.identity(f),estimates=values))
    return dict(source=sha(path),records=records,cam=cam)


def run(tag,trial,groups):
    require(tag.startswith("Move") and trial.isalnum() and native.attach(),"session")
    root=folder(tag)
    _,_,geom,_,_,proof=context(get(root/"group_00/summary.json")["inputs"]["key"])
    require(proof["generated_in_memory"] and not proof["physically_captured"],"synthetic only")
    versions=stamp()
    for i in groups:
        g=root/("group_%02d"%i)
        out=g/("track_"+trial+".json")
        if out.exists():
            v=get(out)
            require(v["versions"]==versions and v["source"]==sha(g/"summary.json"),"rerun invalid")
            continue
        v=process(g,geom,proof)
        require(stamp()==versions,"source changed")
        print("DONE",i,store(out,dict(v,versions=versions,synthetic=True),True),flush=True)

if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("series")
    cli.add_argument("label")
    cli.add_argument("--groups",nargs="+",type=int,choices=range(8),default=list(range(8)))
    a=cli.parse_args()
    run(a.series,a.label,a.groups)
