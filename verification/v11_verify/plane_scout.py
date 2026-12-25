"""Aggregate native supports for the E99 field of view. Read-only, no images.

Report dominant inverse-depth surfaces independently of ground consensus.
These are diagnostics and never target dimensions or a corrected depth map.
"""
from collections import Counter
import argparse
from pathlib import Path
import time
from dev_pixels import np,cv2,sha,store,RESULTS,stamp,require
from geometry_v11 import measure,stationary,burst
from geometry_v11.quality import lattice_floor as lattice,cloud_input
from geometry_v11.optics import native,support
from geometry_v11.studio.stream import Rates
from live_binding import current
from reader_budget import preferred
from scope_live import verify


def surface(v,n,active):
    m=np.linalg.norm(n)
    cover,near=lattice.membership(v,n)
    good=near&active
    num=int(good.sum())
    rec=dict(normal=np.round(n/m,3).tolist(),distance_mm=round(v.fb/m,2),cells=num,
             visible=int((active&cover).sum()))
    if num:
        xy=v.uv[good]
        rec.update(below=int((xy[:,1]>.55*480).sum()),
                   p05_p95=np.rint(np.percentile(xy,[5,95],axis=0)).astype(int).tolist(),
                   median_z=round(float(v.fb/np.median(v.d[good])),1))
    return rec,good


def inspect(raw,cam,meta):
    motion=burst.check([(r["raw_left"].copy(),r["raw_right"].copy()) for r in raw])
    ev=native.Evidence(raw)
    v=lattice.votes(ev,0,cam)
    a=np.ones(len(v.d),bool)
    out=dict(motion=round(motion,3),cells=int(a.sum()),
          strong=int(ev.observed[1].sum()),below=int((v.uv[:,1]>.55*480).sum()))
    if meta:
        out.update(ccl=[int(meta[k]) for k in ("x0","y0","x1","y1")],ccl_z=int(meta["z_mm"]))
    for name,api in (("known",support),("fixed",lattice)):
        try:
            _,info=api.fit(ev,cam,motion)
            out[name]=round(info["height_mm"],1)
        except measure.NUMERIC as e:out[name]=str(e)[:64]
    try:
        n=lattice.propose(v,a,floor=True)
        out["ground_candidate"]=surface(v,n,a)[0]
    except measure.NUMERIC as exc:
        out["ground_reason"]=str(exc)[:64]
    out["layers"]=[]
    for _ in range(4):
        try:
            n=lattice.propose(v,a,floor=False)
        except measure.NUMERIC:break
        info,mask=surface(v,n,a)
        if info["cells"]<22:break
        out["layers"].append(info)
        a&=~mask
    return out


def run(seconds):
    cv2.setNumThreads(1)
    require(6<=seconds<=90 and native.connect(),"setup")
    _,geom,grid=current()
    require(geom.wire.epoch==99,"E99")
    cam=measure.camera(geom)
    rates=Rates()
    logs=[]
    seen=set()
    with preferred(cloud_input.live(geom,grid,reader="direct")) as rx:
        end=time.monotonic()+seconds
        while time.monotonic()<end and not rx.closed and len(logs)<15:
            rates.ingest(rx.drain()[0])
            ring=rx.read(time.perf_counter())[1]
            if len(ring)!=8 or any(f["frame_id"] in seen for f in ring):
                time.sleep(.01)
                continue
            seen.update(f["frame_id"] for f in ring)
            stationary.order(ring)
            raw=[verify(f,geom) for f in ring]
            meta=measure.describe(ring[-1]).get("hw")
            row=inspect(raw,cam,meta)
            logs.append(dict(fid=ring[-1]["frame_id"],**row))
            if len(logs) in (1,9):print(logs[-1],flush=True)
    rates.ingest(rx.drain()[0])
    require(logs and not rx.failure,"no complete exposures")
    for key in ("known","fixed"):print(key,Counter(str(item[key]) for item in logs))
    out=RESULTS/("plane_inventory_"+stamp()+".json")
    print(out.name,store(out,dict(hardware=True,epoch=99,accuracy_verified=False,stored_images=False,
        attempts=logs,rate=rates.report(),revision=sha(Path(__file__)),solver=sha(Path(lattice.__file__)))))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--seconds",type=int,default=20)
    run(p.parse_args().seconds)
