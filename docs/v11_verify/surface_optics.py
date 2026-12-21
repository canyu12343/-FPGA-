"""Measure the same rectified signal that supports the live face. No image log."""
from live_binding import (current, live, RESULTS, Path, stats, rates, stamp, store, time,
                          np, sha, require, mi, reliable, cv2)
from geometry_v11 import measure,face_native
from collections import Counter
import argparse


def patch(image,uv):
    """Screen upper rim only. Neither this nor the other metrics steer the estimator."""
    pts=np.array(uv,float)
    rim=(pts+np.roll(pts,-1,axis=0))*.5
    k=int(np.argmin(rim[:,1]))
    a=pts[k]
    t=pts[(k+1)%4]-a
    n=np.array([t[1],-t[0]])/np.linalg.norm(t)
    if n@(rim.mean(0)-a)<0:n=-n
    grid=a+((np.arange(64)+.5)/64*.6+.2)[:,None,None]*t+np.arange(11)[None,:,None]*n
    x,y=np.rint(grid).astype(int).transpose(2,0,1)
    require(x.min()>=0 and y.min()>=0 and x.max()<640 and y.max()<480,"rim bounds")
    roi=image[y,x]
    return [float(100.*np.mean(roi>=248)),float(roi.mean()),float(np.std(roi))]


def face(f,cam,plane):
    u=np.array(plane["left"])
    poly=cv2.fillConvexPoly(np.zeros((480,640),np.uint8),np.rint(u).astype(np.int32),1)
    poly=cv2.erode(poly,np.ones((23,23),np.uint8),borderType=cv2.BORDER_CONSTANT,borderValue=0)
    # Evaluate all interior points before any fitted inlier trimming.
    mask=reliable(f["disp_q"],f["conf"]) & (poly!=0)
    y,x=np.where(mask)
    if len(x)<32:return {}
    n=np.asarray(plane["normal"])
    den=n@np.asarray(plane["xyz"])
    inv=((x-cam["cx"])*(n[0]/cam["fx"])+(y-cam["cy"])*(n[1]/cam["fy"])+n[2])/den
    d=inv*(cam["fx"]*cam["baseline_mm"])+cam["d_cx"]
    err=f["disp_q"][y,x].astype(float)/64.-d
    info=dict(interior=len(x),usable=100.*len(x)/int(poly.sum()),
              error50=float(np.median(abs(err))),error90=float(np.percentile(abs(err),90)),
              bad1=100.*float(np.mean(abs(err)>1.)),sigma=float(plane["sigma_px"]),
              seenZ=plane["xyz"][2],horizontal=plane["observed"][0],vertical=plane["observed"][1])
    for eye in ("left","right"):
        vals=patch(f[eye],plane[eye])
        info.update({eye+"_"+k:v for k,v in zip(("clip","mean","spread"),vals)})
    return info


def check(geom,cam,f):
    v=face_native.current(f,geom)
    q=measure.describe(f)
    row=dict(key=q["frame"],reason=v["reason"],invalid=q["invalid"],trusted=q["trusted"],
             mu_l=q["luma"][0],mu_r=q["luma"][1],alert=q["alert_ms"],skew=q["dt"],
             cycle=q["location_ms"],hardware=int(q["hw"] is not None))
    if v.get("plane"):row.update(face(f,cam,v["plane"]))
    return row


def run(seconds):
    binding,geom,grid=current()
    require(binding["epoch"] in (93,94) and face_native.attach(),"need native scene")
    require(8<=seconds<=600,"duration")
    dest=RESULTS/("surface_"+stamp())
    dest.mkdir()
    print(dest.name,flush=True)
    meta=dict(binding=binding,script=sha(Path(__file__)),source=sha(face_native.SOURCE),
              binary=sha(face_native.MODULE),reader=mi.version(),seconds=seconds)
    store(dest/"start.json",meta)
    rows,obs=[],[]
    cam=measure.camera(geom)
    start=time.perf_counter()
    with live(geom,grid,tap=True) as rx:
        while time.perf_counter()-start<seconds and not rx.closed:
            obs.extend(rx.drain()[0])
            if rx.dec.fifo:rows.append(check(geom,cam,rx.dec.fifo.popleft()))
            else:time.sleep(.001)
    dt=time.perf_counter()-start
    obs.extend(rx.drain()[0])
    while rx.dec.fifo:rows.append(check(geom,cam,rx.dec.fifo.popleft()))
    ref={(r["frame_id"],r["crc32"],str(r["certificate"]["tick"])) for r in obs}
    require(len(ref)==len(obs) and all((x["id"],x["crc"],x["tick"]) in ref
            for x in (u["key"] for u in rows)),"exposure mismatch")
    require(not rx.failure and rows,"stream fault")
    moment=sorted(set().union(*(r.keys() for r in rows))-{"key","reason"})
    summary={k:stats([r[k] for r in rows if k in r]) for k in moment}
    h=store(dest/"scalars.json",rows)
    result=dict(meta=meta,evidence=h,cam=cam,known_truth=False,captured=True,frames=len(obs),checked=len(rows),
          confirmed=sum("seenZ" in r for r in rows),status=Counter(r["reason"] for r in rows),
          timing=rates(obs,dt),summary=summary,raw=dict(rx.dec.counts))
    store(dest/"report.json",result)
    print(len(obs),len(rows),result["confirmed"],result["status"],result["raw"])
    print({k:summary[k]["p50"] for k in moment})


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--seconds",type=int,default=30)
    run(p.parse_args().seconds)
