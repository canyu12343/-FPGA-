"""Physical, simultaneous comparisons on the same frame. Never write camera pixels."""
from live_binding import current,RESULTS,Path,stamp,store,time,np,cv2,sha,require
from support_predict import table_native,model,native,version
from geometry_v11 import measure as m,isolated_input,recovery_policy as policy
from collections import Counter
import argparse


def trial(frame,geom):
    geom.identity(frame)
    geom.check(frame)
    note=m.describe(frame)
    data=m.planes(frame)
    views={}
    for name in model.METHODS:
        t=time.perf_counter()
        if note["dim"]:
            v=dict(reason="dim")
        else:
            cv2.setRNGSeed(472)
            np.random.seed(472)
            v=model.trial(data,m.camera(geom),name)
        views[name]=dict(v,ms=1.e3*(time.perf_counter()-t))
    chosen=policy.decide(views["native"],views.__getitem__,"rescue")[1]
    return dict(input=note,results=views,recovery=chosen)


def run(count):
    binding,geom,grid=current()
    require(1<=count<=32 and native.attach() and table_native.attach(),"sample count or kernels")
    d=RESULTS/("support_"+stamp())
    d.mkdir()
    print(d.name,flush=True)
    pin=version()
    rows=[]
    with isolated_input.live(geom,grid) as rx:
        for n in range(count):
            deadline=time.perf_counter()+7.
            while True:
                now=time.perf_counter()
                if now>=deadline or rx.closed:raise RuntimeError(rx.failure or "unavailable")
                _,seq,_,_=rx.read(now)
                if seq and now-seq[-1]["seconds"]<.09 and (not rows or
                            m.identity(seq[-1])!=rows[-1]["input"]["frame"]):break
                time.sleep(.003)
            v=trial(seq[-1],geom)
            rows.append(v)
            print(n,v["input"]["frame"]["id"],*[("model" if a.get("box") else
                        a["reason"]) for a in v["results"].values()],v["recovery"],flush=True)
    digest=store(d/"observations.json",rows)
    require(not rx.failure and version()==pin,"runtime failure")
    variants={}
    for name in (*model.METHODS,"rescue"):
        selected=[v["results"][name if name!="rescue" else v["recovery"]] for v in rows]
        reported=[s["box"]["dims"] for s in selected if s.get("box")]
        variants[name]=dict(reported=len(reported),
                            reasons=Counter(s.get("reason") or "missing" for s in selected if not s.get("box")),
                            median_mm=np.median(reported,axis=0).tolist() if reported else None)
    meta=dict(pin=pin,policy=sha(Path(policy.__file__)),source=sha(Path(__file__)),ledger=digest,n=count,
             epoch=binding["epoch"],physical=True,truth=False,results=variants,validated=rx.dec.validated,
             reader=rx.details())
    print("COMPLETE",variants,store(d/"summary.json",meta))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--count",type=int,default=8)
    run(p.parse_args().count)
