"""On the original receiver PC, check the board through the existing station.

No second UDP listener. No photos, depth maps, descriptors, corner coordinates
or calibration writes. The portable OSV8 kit and the OSC9 live service remain
separate acquisition protocols, even when the physical rig is identical.
"""
import argparse,sys
from http.client import HTTPConnection
from urllib.parse import quote
from facet_survey import check,current,DTYPE,m,cv2,np,time,json,Path,require

KIT=Path(__file__).resolve().parents[2]/"verification/teammate_field_kit"/"same_rig"
sys.path.insert(0,str(KIT))
import field,rig_view


def profile():
    cfg,cal=field.manifest()
    _,geom,_=current()
    p=np.array(cal["P1"])
    r=np.array(cal["P2"])
    cam=m.camera(geom)
    expected=dict(fx=p[0,0],fy=p[1,1],cx=p[0,2],cy=p[1,2],
                  d_cx=p[0,2]-r[0,2],baseline_mm=-r[0,3]/p[0,0])
    require(all(abs(cam[k]-v)<1.e-6 for k,v in expected.items()) and
        abs(cam["baseline_mm"]-cal["baseline_mm"])<1.e-6 and
        cfg["fit_sha256"]==cal["fit_sha256"],"different rectification parameters")
    return geom,cal


def receive(h,geom,prev,duration=3.):
    end=time.monotonic()+duration
    while time.monotonic()<end:
        try:
            h.request("GET","/live?align=0&after="+quote(prev,safe=""),
                      headers={"X-OmniStereo":"osc9-v11"})
            r=h.getresponse()
            buf=r.read(3000000)
            if r.status==200 and r.getheader("Content-Type","").startswith("application/octet-stream"):
                meta,_=check(buf,geom)
                if prev==meta["key"]:continue
                frames=np.frombuffer(buf[-640*480*7:],DTYPE).reshape(480,640)
                return meta,frames
        except (TimeoutError,ConnectionError):
            h.close()
        time.sleep(.035)
    raise TimeoutError("no fresh OSC9 exposure")


def corners(im):
    flags=cv2.CALIB_CB_NORMALIZE_IMAGE|cv2.CALIB_CB_ACCURACY
    ok,x=cv2.findChessboardCornersSB(im,(9,6),flags=flags)
    if not ok:return None
    grid=x.reshape(6,9,2).astype(float)
    if grid[0,-1,0]<grid[0,0,0]:grid=grid[::-1,::-1]
    if grid[-1,0,1]<=grid[0,0,1]:return None
    return grid.reshape(54,2)


def geometry(points,cal):
    # Only for a known calibration grid. No parcel measurement uses these rays.
    first,second=points
    d=first[:,0]-second[:,0]
    dy=np.abs(first[:,1]-second[:,1])
    p=np.array(cal["P1"])
    r=np.array(cal["P2"])
    pos=(d>p[0,2]-r[0,2])
    med,high=np.percentile(dy,[50,95])
    result=dict(positive=float(pos.mean()),dy_median_px=float(med),dy_p95_px=float(high))
    if not np.all(pos):return dict(result,status="REVIEW" if pos.mean()>.85 else "EYE_ORDER")
    q=cv2.triangulatePoints(p,r,first.T,second.T)
    if not np.isfinite(q).all() or np.any(abs(q[3])<1.e-8):return dict(result,status="REVIEW")
    xyz=(q[:3]/q[3]).T
    if xyz[:,2].min()<=0.:return dict(result,status="REVIEW")
    grid=xyz.reshape(6,9,3)
    # Averaging entire rows/columns is less sensitive to triangulation
    # noise than measuring a 1-cell distance at every individual corner.
    cols=np.linalg.norm((grid[:,-1]-grid[:,0]).mean(0))/8.
    rows=np.linalg.norm((grid[-1]-grid[0]).mean(0))/5.
    return dict(result,status="OK" if high<=.5 else "REVIEW",
                pitch_x_mm=float(cols),pitch_y_mm=float(rows),
                median_z_mm=float(np.median(xyz[:,2])))


def summarize(frames,cal,method):
    raw=[np.ascontiguousarray(frames[k]) for k in ("raw_left","raw_right")]
    info=dict(method=method,means=[float(x.mean()) for x in raw],
              clipped_pct=[100.*float((x>=250).mean()) for x in raw])
    if method=="texture":return dict(info,**rig_view.check(*raw,cal))
    pts=list(map(corners,raw))
    if any(x is None for x in pts):
        return dict(info,status="INCOMPLETE",eyes=[x is not None for x in pts])
    fits=[]
    for j,z in zip(("1","2"),pts):
        K,D,R,P=[np.array(cal[k+j],float) for k in "KDRP"]
        fits.append(cv2.undistortPoints(z.reshape(-1,1,2),K,D,R=R,P=P).reshape(-1,2))
    report=geometry(fits,cal)
    direct=[corners(np.ascontiguousarray(frames[k])) for k in ("left","right")]
    result=dict(info,raw=report,matches=54)
    if any(v is None for v in direct):return dict(result,status="CHECK_HARDWARE")
    applied=geometry(direct,cal)
    delta=[float(np.percentile(np.linalg.norm(a-b,axis=1),95)) for a,b in zip(fits,direct)]
    status="OK" if (report["status"]==applied["status"]=="OK" and max(delta)<1.) else "REVIEW"
    return dict(result,hardware=applied,map_p95_px=delta,status=status)


def main(method,count):
    cv2.setNumThreads(1)
    geom,cal=profile()
    print(json.dumps(dict(epoch=int(geom.wire.epoch),cal=int(geom.wire.calib_id),
        baseline_mm=cal["baseline_mm"],fx=cal["fx"],square_mm=cal["square_mm"],
        file_p95_px=cal["p95_vertical_px"],saved_images=0)),flush=True)
    if method=="files":return
    require(1<=count<=60,"count")
    h=HTTPConnection("127.0.0.1",18613,timeout=1.5)
    previous=""
    try:
        for _ in range(count):
            meta,f=receive(h,geom,previous)
            previous=meta["key"]
            row=summarize(f,cal,method)
            print(json.dumps(dict(row,frame=meta["frame"]["id"]),allow_nan=False),flush=True)
    finally:h.close()


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("method",choices=("files","texture","checker"))
    p.add_argument("--count",type=int,default=3)
    try:main(**vars(p.parse_args()))
    except TimeoutError as err:raise SystemExit(str(err))
