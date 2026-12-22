"""Numerical negative test for empty-reference acquisition. No physical pictures on disk."""
from collections import Counter
from entry_predict import (get,sha,store,Path,time,cv2,np,m,require,acquire,
              restore,plane,argparse,table_native,native)
from geometry_v11 import bench_monitor as live
from geometry_v11 import radiometry


def assess(geom,frames):
    try:
        if len(frames)==1:
            data=m.planes(frames[0])
            desk=plane.Setup(m.camera(geom),tuple(x.astype("f") for x in data[:2]),*data[2:])
        else:desk=plane.Setup.capture(geom,frames)
        n,blocked=live.obstruction(desk,frames[-1])
        return dict(state="desk_occupied" if blocked else "accepted",peak=n)
    except m.NUMERIC as e:return dict(state=str(e)[:80])


def physical():
    from live_binding import current,live as receive,RESULTS,stamp
    binding,geom,grid=current()
    dest=RESULTS/("vacancy_"+stamp())
    dest.mkdir()
    used=set()
    rows=[]
    t=time.perf_counter()
    with receive(geom,grid) as rx:
        while len(rows)<6 and time.perf_counter()-t<24 and not rx.closed:
            rx.drain()
            _,ring,_,_=rx.read(time.perf_counter())
            if len(ring)<8 or any(item["frame_id"] in used for item in ring[-8:]):
                time.sleep(.004)
                continue
            frames=ring[-8:]
            used.update(f["frame_id"] for f in frames)
            rows.append(dict(first=m.identity(frames[0]),last=m.identity(frames[-1]),**assess(geom,frames)))
    report=Counter(r["state"] for r in rows)
    store(dest/"check.json",dict(epoch=binding["epoch"],sample=rows,report=report,physical=True,
        reference_enabled=False,code=[sha(Path(p)) for p in (__file__,plane.__file__,live.__file__)]))
    print(dest.name,report)
    require(len(rows)==6 and not rx.failure,"incomplete")


def compare(series):
    root,geom,proof=acquire(series)
    rows=[]
    groups=48 if series=="Burst1" else 8
    for k in range(groups):
        folder=root/("group_%02d"%k)
        raw=get(folder/"summary.json")
        require(raw["inputs"]==proof,"inputs")
        schedule=[list(range(1,9))] if series=="Burst1" else [[j] for j in range(9)]
        for slots in schedule:
            frames=[restore(folder,raw["frames"][i],geom) for i in slots]
            rows.append(dict(group=k,slots=slots,source=m.identity(frames[-1]),**assess(geom,frames)))
    # Only the declared order of the acquisitions is needed here. No box geometry.
    for empty in (True,False):
        samples=[r for r in rows if ((r["group"] if series=="Burst1" else r["slots"][0])%3==0)==empty]
        print(series,"empty" if empty else "occupied",len(samples),Counter(r["state"] for r in samples),
              [r.get("peak","-") for r in samples],flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("series",choices=("Range1","Burst1","instrument"))
    arg=p.parse_args()
    cv2.setNumThreads(1)
    require(table_native.attach() and native.attach() and radiometry.attach(),"kernels")
    if arg.series=="instrument":physical()
    else:compare(arg.series)
