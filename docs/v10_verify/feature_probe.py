"""Sparse optical consistency test. Does not generate a depth image, feed the
live receiver, or store any coordinates. Only compare FPGA codes at preselected
keypoints. Do not exclude optical matches based on disparity or vertical sign.
"""
from optics_wire import (ROOT,sys,time,dump,Path,cv2,np,threading,socket,SOURCE,Profile,
    reliable,BufferedReceiver,identity,W,H,need,json,digest)
from contest_record_v9 import new_run,Session
from live_rate import audit
import statistics
def pct(mask):return round(100.*float(np.mean(mask)),4)
def quantile(values):
    return [round(float(v),5) for v in np.quantile(values,[.1,.5,.9])]

def align(left,right,fpga,conf):
    if any(x.shape!=(H,W) or x.dtype!=np.uint8 for x in (left,right)):
        raise ValueError("raster")
    a,b=np.ascontiguousarray(left),np.ascontiguousarray(right)
    alg=cv2.SIFT_create(nfeatures=550,contrastThreshold=.03)
    (u,da),(v,db)=[alg.detectAndCompute(k,None) for k in (a,b)]
    m=dict(features=[len(u),len(v)],usable=False)
    if min(m["features"])<24:return dict(m,reason="texture")
    matcher=cv2.BFMatcher(cv2.NORM_L2)
    def pairs(x,y):
        return {i.queryIdx:i.trainIdx for i,j in matcher.knnMatch(x,y,k=2) if i.distance<.72*j.distance}
    uv,vu=pairs(da,db),pairs(db,da)
    # A single keypoint can yield several orientations. Count it only once.
    ids=set()
    pts=[]
    for i,j in uv.items():
        if vu.get(j)!=i:continue
        cell=tuple(round(f) for f in (*u[i].pt,*v[j].pt))
        if cell not in ids:
            ids.add(cell)
            pts.append((u[i].pt,v[j].pt))
    m["mutual"]=len(pts)
    if len(pts)<24:return dict(m,reason="few_distinct_points")
    p,q=[np.ascontiguousarray(z) for z in np.array(pts,dtype='f').transpose(1,0,2)]
    raw=p[:,1]-q[:,1]
    m['raw_dy']=quantile(raw)
    def track(a,b,x,target):
        return cv2.calcOpticalFlowPyrLK(a,b,x,target.copy(),winSize=(13,13),maxLevel=0,
                   criteria=(cv2.TERM_CRITERIA_COUNT|cv2.TERM_CRITERIA_EPS,24,.002),
                   flags=cv2.OPTFLOW_USE_INITIAL_FLOW,minEigThreshold=1.e-4)
    r,s,_=track(a,b,p,q)
    back,t,_=track(b,a,r,p)
    # Screen only for registration quality and borders, never for small dy.
    keep=(s.ravel()>0)&(t.ravel()>0)&(np.linalg.norm(back-p,axis=1)<.45)
    for pt in (p,q,r):
        keep&=((pt>=9)&(pt<np.array([W-9,H-9]))).all(axis=1)
    x=p[keep]
    y=r[keep]
    dy=x[:,1]-y[:,1]
    m['kept']=len(dy)
    if len(dy)<24:return dict(m,reason="few_reversible_points")
    tiles=(x[:,1]//(H/3)).astype('i')*4+(x[:,0]//(W/4)).astype('i')
    medians=[np.median(dy[tiles==j]) for j in set(tiles) if np.sum(tiles==j)>=3]
    m['cells_with_three']=len(medians)
    if len(medians)<4:return dict(m,reason="concentrated_points")
    m.update(usable=True,dy=quantile(dy),abs_dy=quantile(abs(dy)),cell_medians=quantile(medians),
             within_one=float(np.mean(abs(dy)<=1.)),mad=float(np.median(abs(dy-np.median(dy)))))
    du=x[:,0]-y[:,0]
    ix,iy=np.rint(x).astype('i').T
    q=fpga[iy,ix]
    c=conf[iy,ix]
    valid=reliable(q,c)
    m.update(dx=quantile(du),positive=pct(du>0.),outside=pct((du<=0)|(du>=96)),
            reliable=pct(valid),refined=pct((c&128)!=0))
    for k,t in (("valid",valid),("refined_valid",valid&((c&128)!=0))):
        if int(t.sum())>=5:
            e=np.abs(q[t].astype('f')/64.-du[t])
            m[k]=dict(n=int(t.sum()),absolute_difference_px=quantile(e),inside2=pct(e<2.))
    return m


def measure(f):
    need(f["calib_id"]==0 and f["cfg_epoch"]==1 and f["flags"]==13 and f["frac"]==6,"diagnostic mode")
    a=align(f["raw_left"],f["raw_right"],f["disp_q"],f["conf"])
    return dict(a,frame=f["frame_id"],tick=f["certificate"]["tick"],crc=f["crc32"])
def summary(rows):
    good=[r for r in rows if r["usable"]]
    info=dict(n=len(rows),usable=len(good))
    if good:
        for field in ("kept","cells_with_three","dx","dy","positive","outside","reliable","refined"):
            info[field]=np.median([r[field] for r in good],axis=0).tolist()
        for field in ("valid","refined_valid"):
            v=[r[field] for r in good if field in r]
            if v:info[field]=dict(frames=len(v),abs_diff=np.median([r["absolute_difference_px"] for r in v],axis=0).tolist(),
                                    inside2=float(np.median([r["inside2"] for r in v])))
    return info
def run(dest,duration):
    need(dest.parent.parent==ROOT/"board_test_kit/results_v10" and dest.parent.name.startswith("wired_")
         and 3<=duration<=120,"path and time")
    dest.mkdir()
    cv2.setNumThreads(1)
    p=Profile()
    rx=BufferedReceiver(p)
    rows=[]
    stop=threading.Event()
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as s:
        s.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,16<<20)
        s.bind(("",SOURCE[1]))
        d=new_run()
        session=Session(d,p,None,source="udp_headless")
        print(d,flush=True)
        th=threading.Thread(target=rx.run,args=(s,stop),daemon=True)
        th.start()
        t0=limit=time.perf_counter()
        last=None
        failure=""
        try:
            while time.perf_counter()-t0<duration:
                if rx.closed:raise RuntimeError(rx.failure or "receiver stopped")
                session.collect(rx)
                now=time.perf_counter()
                _,frames,_,_=rx.read(now)
                if frames and now>=limit and frames[-1]["seconds"]!=last and 0<=now-frames[-1]["seconds"]<.3:
                    last=frames[-1]["seconds"]
                    limit=now+.55
                    rows.append(measure(frames[-1]))
                    if len(rows)%15==1:print(summary(rows[-15:]),flush=True)
                stop.wait(.008)
        except BaseException as e:
            failure=str(e) or type(e).__name__
            raise
        finally:
            stop.set()
            th.join(2.)
            session.finish(rx,time.perf_counter(),rx.failure or failure or ("thread" if th.is_alive() else ""))
    evidence=audit(d.name)
    support={(i["frame_id"],i["certificate"]["tick"],i["crc32"]) for i in session.rows}
    need(rows and all((v["frame"],v["tick"],v["crc"]) in support for v in rows),"no confirmed samples")
    stats=summary(rows)
    with (dest/"summary.json").open("x",encoding="utf8") as f:
        f.write(dump(dict(session=d.name,stats=stats,observations=rows,metric=False,
            driver=digest(Path(__file__)),receipt=evidence["inputs"]))+"\n")
    print(stats,flush=True)
if __name__=="__main__":run(Path(sys.argv[1]).resolve(),int(sys.argv[2]))
