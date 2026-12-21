"""Simulated camera data after VGA compiled RTL and full packet validation.

Run on all restored exposures, including frames containing a moving object.
No labels imported here. This does not time the network or physical board.
"""
from range_predict import identity,folder,restore,Path,require,sha,get,store,time,m,np,argparse
from burst_stream import context as noisy
from desk_predict import fingerprint,desk
from geometry_v11 import face_native as primary


def versions():
    return dict(base=fingerprint(),local={p.name:sha(p) for p in
               (Path(__file__),Path(primary.__file__),primary.SOURCE,primary.MODULE)})


def compare(f,geom):
    t=time.perf_counter()
    native=primary.current(f,geom)
    native["ms"]=1.e3*(time.perf_counter()-t)
    cam=m.camera(geom)
    out=dict(front=native)
    for mode in ("checked","local","full"):
        t=time.perf_counter()
        geom.identity(f)
        cert=f["certificate"]
        require(cert["loc_ok"] and not cert["loc_error"] and not m.describe(f)["dim"],"unusable sensor")
        item=desk.position(m.planes(f),cam,mode)
        out[mode]=dict(item,ms=1.e3*(time.perf_counter()-t))
    return dict(frame=m.identity(f),out=out,proposal=m.describe(f)["hw"])


def run(series,label):
    require(series.startswith(("Range","Burst")) and label.isalnum() and primary.attach(),"arguments")
    root=folder(series)
    dst=root/("locate_"+label+".json")
    require(not dst.exists(),"tag")
    first=get(root/"group_00/summary.json")
    _,_,geom,_,_,proof=(identity if series.startswith("Range") else noisy)(first["inputs"]["key"])
    require(proof["generated_in_memory"] and not proof["physically_captured"],"development only")
    sig=versions()
    groups=[]
    for i in range(8 if series.startswith("Range") else 48):
        g=root/("group_%02d"%i)
        path=g/"summary.json"
        a=get(path)
        require(a["k"]==i and len(a["frames"])==10 and a["inputs"]==proof,"input changed")
        items=[compare(restore(g,r,geom),geom) for r in a["frames"]]
        groups.append(dict(records=items,source=sha(path)))
        print(i,flush=True)
    require(versions()==sig,"estimator changed")
    print("SEALED",store(dst,dict(source=sig,records=groups,cam=m.camera(geom),synthetic=True,
             fast=bool(desk.surface_ops_v9.native())),True))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("series")
    p.add_argument("label")
    a=p.parse_args()
    run(a.series,a.label)
