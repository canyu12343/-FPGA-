"""Time the actual synthetic UI controller incl. dispatch stalls; retain failed runs.

No monkey-patches outside this short-lived replay process, no camera.
"""
import argparse,time,threading
from test_follow import browser,follow,ui,m
import test_refit_window
from geometry_v11 import current_shape,table_native
from dev_pixels import WORK,Path,sha,stamp,store,np


def capture(series,tag,meter):
    rows=[]
    ctx=threading.local()
    old=follow.step
    marker=lambda:time.perf_counter()
    clock=lambda:time.thread_time()
    def timed(geom,session,f,*args,**kwargs):
        start=marker()
        row=dict(start=start,id=f["frame_id"],arrive=f["seconds"],age=1.e3*(start-f["seconds"]))
        ctx.row=row
        cpu=clock()
        try:
            result=old(geom,session,f,*args,**kwargs)
            row.update(kind=result["label"],evidence=result["verified_lines"],distance=result["box"]["rig_range_mm"])
            return result
        except Exception as e:
            row.update(reason=str(e)[:60])
            raise
        finally:
            row.update(ms=1.e3*(marker()-start),cpu=1.e3*(clock()-cpu))
            rows.append(row)
            ctx.row=None
    follow.step=timed
    def hook(cls,func,key):
        wrapped=getattr(cls,func)
        def profile(*args,**kwargs):
            obs=getattr(ctx,"row",None)
            if obs is None:return wrapped(*args,**kwargs)
            cpu=clock()
            t=marker()
            try:return wrapped(*args,**kwargs)
            finally:
                obs[key]=obs.get(key,0.)+1.e3*(marker()-t)
                obs[key+"_cpu"]=obs.get(key+"_cpu",0.)+1.e3*(clock()-cpu)
        setattr(cls,func,profile)
    for group,method,field in ((follow.em.Anchor,"locate","pose"),(m,"planes","pixels"),
           (current_shape.LiveFit,"measure","shape"),(table_native.Profile,"estimate","strips"),
           (m,"geometry","model"),(table_native,"witness","witness")):
        hook(group,method,field)
    mode="meter" if meter else "poses"
    try:
        if meter:test_refit_window.run(series,tag,False)
        else:browser(series,tag,True)
    finally:
        file=WORK/("service_"+mode+"_"+stamp()+".json")
        print("TIME",file.name,store(file,dict(mode=mode,rows=rows,synthetic=True,sources={
              p.name:sha(p) for p in (Path(__file__),Path(follow.__file__),Path(ui.__file__),
                                       table_native.MODULE,Path(current_shape.__file__))})))
        def stats(data):
            return np.percentile(data,[50,95,100],axis=0).round(2).tolist() if len(data) else None
        print("Time ms",len(rows),{k:stats([r[k] for r in rows if k in r]) for k in
                ("ms","cpu","age","pose","pixels","shape","strips","model","witness")})
        if rows:
            print("Longest",sorted([(round(r["ms"],2),i,round(r["age"],2),round(r["cpu"],2))
                     for i,r in enumerate(rows)],reverse=True)[:6])


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("series")
    p.add_argument("label")
    p.add_argument("--meter",action="store_true")
    a=p.parse_args()
    capture(a.series,a.label,a.meter)
