"""Trace runtime of the current geometric solver only, on sealed synthetic native observations."""
from range_predict import restore,get,sha,require,Path,folder,np,cv2,time,m,identity
from pose_bank import native
from dev_pixels import WORK,stamp,store
import cProfile, pstats, argparse
from collections import Counter


def load(name,parts):
    root=folder(name)
    packets=[root/("group_%02d"%i) for i in parts]
    inputs=get(packets[0]/"summary.json")["inputs"]
    _,_,geom,_,_,proof=identity(inputs["key"])
    require(proof==inputs and proof["generated_in_memory"] and not proof["physically_captured"],"source")
    for dest in packets:
        summary=get(dest/"summary.json")
        require(summary["inputs"]==inputs,"different profile")
        for r in summary["frames"]:
            yield restore(dest,r,geom),geom


def trace(name,parts):
    require(name.startswith("Range") and native.attach(),"native")
    prof=cProfile.Profile(timer=time.thread_time)
    summary=[]
    for f,geom in load(name,parts):
        cv2.setRNGSeed(472)
        np.random.seed(472)
        start=time.perf_counter()
        t0=time.thread_time()
        out=prof.runcall(m.solve,f,geom,"live_model")
        summary.append(dict(wall=1.e3*(time.perf_counter()-start),cpu=1.e3*(time.thread_time()-t0),
                    box=out.get("box") is not None,reason=out.get("reason")))
        if len(summary)%10==0:print(len(summary),"frames")
    stats=pstats.Stats(prof).strip_dirs()
    bytime=sorted([(v[2],v[3],v[0],str(k)) for k,v in stats.stats.items()],reverse=True)
    cumulative=sorted([(v[3],v[2],v[0],str(k)) for k,v in stats.stats.items()],reverse=True)
    print("ms",[np.percentile([r[k] for r in summary],[50,90,100]).round(1) for k in ("cpu","wall")])
    print("Self",[(round(t,2),a,k[:55]) for t,c,a,k in bytime[:14]])
    print("Inclusive",[(round(t,2),a,k[:50]) for t,c,a,k in cumulative[:17]])
    print("Tally",Counter(r["box"] for r in summary))
    store(WORK/("runtime_"+stamp()+".json"),dict(total=stats.total_tt,replay=name,groups=parts,
              rows=summary,profiled=True,physical=False,cumulative=cumulative,self=bytime))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("name")
    p.add_argument("--groups",nargs="+",type=int,choices=range(8),default=[0,3,5,6])
    a=p.parse_args()
    trace(a.name,a.groups)
