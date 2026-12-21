"""Development-only perturbations of sealed TRAIN inputs. No field calibration."""
from pose_bank import (versions,source,follow,Path,time,np,require,store,sha,WORK,argparse,measure as m)
from geometry_v11 import edge_motion as em
from dev_pixels import stamp
from collections import Counter


def shifted(arr,offset):
    # Pure numerical test of correspondences. No depth is extrapolated.
    b=np.zeros_like(arr)
    if offset>0:b[:,offset:]=arr[:,:-offset]
    elif offset<0:b[:,:offset]=arr[:,-offset:]
    else:b[:]=arr
    return b


def cases(data):
    a,b,q,c=data
    dark=np.zeros_like(c)
    yield "same",data,0
    yield "tiny",tuple(shifted(v,3) for v in data),3
    yield "negative",tuple(shifted(v,-4) for v in data),-4
    yield "gain",(np.minimum(a.astype(float)*.90,255).astype("u1"),
                  np.minimum(b.astype(float)*.90,255).astype("u1"),q,c),0
    yield "no_left",(dark,b,q,c),None
    yield "no_right",(a,dark,q,c),None
    yield "no_depth",(a,b,q,dark),None
    yield "wrong_depth",(a,b,np.zeros_like(q),c),None
    yield "moved",tuple(shifted(v,50) for v in data),None
    yield "unmatched_pair",(a,shifted(b,7),q,c),None


def check(a,data,mode,dx):
    t=time.perf_counter()
    try:
        z=a.locate(data,mode=mode)
        shift=a.frame.project(np.asarray(z["p"]))["uv"]-a.home
        h=shift.mean(axis=(0,1))
        err=float(np.linalg.norm(h-[dx,0])) if dx is not None else None
        return dict(ok=True,shift=h.tolist(),error=err,delta=z["p"][3:],
              ms=1000.*(time.perf_counter()-t),fraction=z["fraction"])
    except m.NUMERIC as e:return dict(ok=False,reason=str(e)[:90])


def run(tag,group,modes):
    path=WORK/("movement_"+stamp()+".json")
    code={f.name:sha(f) for f in [Path(__file__),Path(em.__file__),Path(em.__file__).with_name("direct_box.py"),source(tag,group)]}
    report=[]
    for i,entry,data,cam in follow(tag,group):
        if not entry["base"].get("box"):continue
        try:a=em.Anchor(entry["base"]["box"],cam,data)
        except m.NUMERIC as e:
            report.append(dict(i=i,error=str(e),runs={}))
            continue
        v=dict(i=i,runs={})
        for k,d,dx in cases(data):
            v["runs"][k]={mode:check(a,d,mode,dx) for mode in modes}
        report.append(v)
        if len(report)%20==0:print(len(report),flush=True)
    print(path.name,store(path,dict(training=True,source=code,group=group,records=report),True))
    details=Counter(v["error"] for v in report if not v["runs"])
    print("blocked start",details)
    for route in modes:
        for kind,_,dx in cases(data):
            rows=[v["runs"][kind][route] for v in report if v["runs"]]
            good=[v for v in rows if v["ok"]]
            print(route,kind,len(good),len(rows),
                  np.round(np.percentile([r["error"] for r in good],[50,95,100]),4)
                    if dx is not None and good else "control",flush=True)

if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("tag")
    cli.add_argument("group",choices=("rtl","vga"))
    cli.add_argument("--modes",nargs="+",choices=("pose","free"),default=["pose","free"])
    a=cli.parse_args()
    run(a.tag,a.group,a.modes)
