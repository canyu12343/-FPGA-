"""Pair the old and new optical kernels on exactly the same pose initialization.

No labels, best-case pose selection, changing box parameters or socket.
"""
from latency_breakdown import stages,np,Path,WORK,get,store,stamp,time,require,m,argparse
from geometry_v11 import current_shape as solve,table_native
from dev_pixels import sha
from collections import Counter


def run(series,tag,repeats):
    require(table_native.attach() and 1<=repeats<=12,"build or repeats")
    rows=[]
    controls=Counter()
    for n,desk,anchor,data,proof in stages(series,tag,range(8)):
        candidate=solve.LiveFit(desk)
        for trial in range(repeats):
            p=np.zeros(6)
            for i,d in enumerate(data[2:],2):
                raw=proof["records"][i-1]["methods"]
                t=time.perf_counter()
                try:track=anchor.locate(d,p,mode="pose")
                except m.NUMERIC:
                    require(not raw["inherited"].get("box"),"registration changed")
                    controls["lost"]+=1
                    break
                p=track["p"]
                init=1.e3*(time.perf_counter()-t)
                require(raw["inherited"].get("box"),"phantom pose")
                result={}
                for method in (("oracle","table") if (trial+i)%2 else ("table","oracle")):
                    t=time.perf_counter()
                    try:
                        fit=desk.measure(d,p,use_depth=False) if method=="oracle" else candidate.measure(d,p)
                    except m.NUMERIC as exc:fit=dict(reason=str(exc)[:60])
                    result[method]=(fit,1.e3*(time.perf_counter()-t))
                a,orig=result["oracle"]
                b,new=result["table"]
                require(bool(a.get("box"))==bool(b.get("box"))==bool(raw["edges"].get("box")),"different acceptance")
                if not a.get("box"):
                    controls["rejected"]+=1
                    continue
                require(not b["inherited_dimensions"] and a["steps"]==b["steps"],"inherited or convergence")
                delta=max(abs(np.array(a["box"][k])-b["box"][k]).max() for k in ("xyz","dims","corners"))
                require(delta<.001 and all(abs(a["depth_proof"][k]-b["depth_proof"][k])<.001
                          for k in a["depth_proof"]),"metric disagreement")
                rows.append(dict(n=n,i=i,repetition=trial,delta=float(delta),pose_ms=init,orig=orig,new=new,
                                 orig_ms=orig+init,fast_ms=new+init))
                if trial==0:
                    for reason,observation in (("no_depth",(*d[:3],np.zeros_like(d[3]))),
                              ("no_right",(d[0],np.zeros_like(d[1]),*d[2:]))):
                        try:candidate.measure(observation,p)
                        except m.NUMERIC:controls[reason]+=1
                        else:raise AssertionError("unwitnessed result")
        print("TIMED",n,len(rows),flush=True)
    timing={k:np.percentile([v[k] for v in rows],[50,95,100]).round(6).tolist()
         for k in ("delta","pose_ms","orig","new","orig_ms","fast_ms")}
    local=[Path(__file__),Path(solve.__file__),Path(table_native.__file__),table_native.SOURCE,table_native.MODULE]
    file=WORK/("current_"+stamp()+".json")
    print(timing,controls)
    print(file.name,store(file,dict(rows=rows,timing=timing,controls=controls,source=series,
         version={p.name:sha(p) for p in local},repeats=repeats,synthetic=True)))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("series")
    p.add_argument("tag")
    p.add_argument("--repeats",type=int,default=3)
    a=p.parse_args()
    run(a.series,a.tag,a.repeats)
