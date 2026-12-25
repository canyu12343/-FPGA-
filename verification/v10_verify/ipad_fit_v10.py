"""Fit this stereo rig from rectified-resolution RAW corner pairs, not images.
Only the 9 by 6 inner intersections and the independently measured pitch are used.
Fit/check assignment is fixed in the capture record before observations are seen.
"""
from pathlib import Path
import json,sys,hashlib,re,argparse,math,zlib,os
ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/"board_test_kit/results_v10"
sys.path.insert(0,str(ROOT/"software/host_pc"))
import calibration_pack_v9 as cp
from calibration_pack_v9 import np,cv2,need,digest,save
SIZE=(640,480)
EPS=(cv2.TERM_CRITERIA_EPS|cv2.TERM_CRITERIA_MAX_ITER,80,1.e-9)
def load(p):return json.loads(p.read_bytes())
def read(key):
    need(re.fullmatch("ipad_[0-9]{8}_[0-9]{6}_[0-9]{6}",key),"folder")
    d=OUT/key
    need(d.resolve()==d and d.is_dir(),"input")
    m=load(d/"manifest.json")
    need(m['source']=='VGA_RAW' and m['grid']==[9,6] and m['image_files'] is False and
        m['version']==digest(Path(__file__).with_name('ipad_corners_v10.py')), "capture profile")
    p=m['profile']
    cert=load(OUT/"timing"/(p['image']+'.json'))
    need(p["epoch"]==cert["epoch"]==89 and p["sha"]==cert["sha"] and p["grid"]==cert["grid"]
         and not p["metric"] and cert["pass_internal"],"board identity")
    files=sorted(d.glob('pose_*.json'))
    fit=[];check=[];seen=set()
    for i,f in enumerate(files,1):
        r=load(f)
        hold=i%5==0
        need(f.resolve()==f and r['index']==i and r['split']==('check' if hold else 'fit') and
             r['epoch']==p['epoch'] and abs(r['skew'])<=1. and 0<=r['drift_px']<=3.5 and
             re.fullmatch("[0-9A-F]{8}",r["crc"]) and (r["frame"],r["tick"]) not in seen,'invalid receipt')
        seen.add((r['frame'],r['tick']))
        eyes=[]
        for k in "LR":
            pts=np.asarray(r[k],np.float32)
            need(pts.shape==(54,2) and np.isfinite(pts).all() and (pts>=0.).all() and
                 (pts<SIZE).all() and pts[8,0]>pts[0,0] and pts[45,1]>pts[0,1],"corner geometry")
            eyes.append(pts.reshape(-1,1,2))
        (check if hold else fit).append((i,*eyes))
    manifest={p.name:digest(p) for p in [d/'manifest.json',*files]}
    return d,fit,check,manifest
def describe(views):
    if not views:return {}
    v=np.array([a[:,0,:] for _,a,_ in views])
    xy=v.mean(1)
    w=np.linalg.norm(v[:,0]-v[:,8],axis=1)
    h=np.linalg.norm(v[:,0]-v[:,45],axis=1)
    lr=np.log(h/np.linalg.norm(v[:,8]-v[:,-1],axis=1))
    tb=np.log(w/np.linalg.norm(v[:,45]-v[:,-1],axis=1))
    return dict(groups=len(v),span_px=np.ptp(xy,axis=0).round(1).tolist(),
        ranges=np.round([w.min(),w.max()],1).tolist(),tilt_lr=np.round([lr.min(),lr.max()],3).tolist(),
        tilt_tb=np.round([tb.min(),tb.max()],3).tolist(),
        coverage=float(cv2.contourArea(cv2.convexHull(v.reshape(-1,2)))/(640*480)))
def eligible(views):
    stats=describe(views)
    return bool(len(views)>=16 and min(stats["span_px"])>=85 and
        stats["coverage"]>=.32 and min(np.ptp(stats["tilt_lr"]),np.ptp(stats["tilt_tb"]))>=.085)
def board(pitch):
    o=np.zeros((54,3),np.float32)
    o[:,:2]=np.mgrid[:9,:6].T.reshape(-1,2)*pitch
    return o
def fit(views,pitch):
    l,r=[list(v) for v in zip(*(q[1:] for q in views))]
    obj=[board(pitch)]*len(l)
    basic=cv2.CALIB_FIX_K3
    def mono(u):
        v,K,D,rot,t=cv2.calibrateCamera(obj,u,SIZE,None,None,flags=basic,criteria=EPS)
        return K,D,v
    k1,d1,m1=mono(l)
    k2,d2,m2=mono(r)
    result=cv2.stereoCalibrateExtended(obj,l,r,k1,d1,k2,d2,SIZE,None,None,
              flags=cv2.CALIB_USE_INTRINSIC_GUESS|basic,criteria=EPS)
    score,k1,d1,k2,d2,R,T,E,F=result[:9]
    per=np.asarray(result[-1])
    need(per.shape==(len(views),2),"residual layout")
    r1,r2,p1,p2,Q,A,B=cv2.stereoRectify(k1,d1,k2,d2,SIZE,R,T,flags=cv2.CALIB_ZERO_DISPARITY,alpha=0.)
    base=float(-p2[0,3]/p2[0,0])
    return dict(size=list(SIZE),train=len(views),square_mm=float(pitch),mono_rms=[m1,m2],rms=float(score),
              baseline_mm=base,fx=float(p1[0,0]),mono_model="pinhole_k1_k2_p1_p2",alpha=0.,
              fit_ids=[i for i,l,r in views],errors=per.tolist(),extent=describe(views),
              **{k:v.tolist() for k,v in zip("K1 D1 K2 D2 R T R1 R2 P1 P2 Q".split(),(k1,d1,k2,d2,R,T,r1,r2,p1,p2,Q))})
def solve(poses,pitch):
    # A bad view can be discarded by fit residual only. Check poses remain
    # disjoint and untouched, including their order. Keep all discarded IDs.
    need(eligible(poses),"need a wider and more tilted set of training poses")
    used=list(poses);rejected=[]
    for iteration in range(4):
        v=fit(used,pitch)
        z=np.max(v["errors"],1)
        med=np.median(z)
        r=int(z.argmax())
        if iteration==3 or z[r]<=max(.42,med+4.5*max(.025,np.median(abs(z-med))*1.4826)):break
        reduced=used[:r]+used[r+1:]
        if not eligible(reduced):break
        rejected.append(dict(index=used[r][0],worst_rms=float(z[r])))
        used=reduced
    v["excluded_fit"]=rejected
    return v
def checks(cal,test):
    out=[];before=[];after=[];spaces=[];block=[]
    for i,left,right in test:
        def warp(a,j):
            K,D,R,P=[np.asarray(cal[k+j]) for k in "KDRP"]
            return cv2.undistortPointsIter(a.astype(float),K,D,R,P,EPS).reshape(54,2)
        p,q=warp(left,'1'),warp(right,'2')
        z=abs(p[:,1]-q[:,1])
        raw=abs(left[:,0,1]-right[:,0,1])
        a=cv2.triangulatePoints(np.asarray(cal["P1"]),np.asarray(cal["P2"]),p.T.copy(),q.T.copy())
        xyz=(a[:3]/a[3:]).T
        need(np.isfinite(xyz).all() and np.min(xyz[:,2])>0,"invalid triangulation")
        ext=xyz.reshape(6,9,3)
        wide=np.linalg.norm(ext[:,-1]-ext[:,0],axis=1)/(8*cal["square_mm"])
        tall=np.linalg.norm(ext[-1]-ext[0],axis=1)/(5*cal["square_mm"])
        size=np.abs(100.*(np.r_[wide,tall]-1.))
        spaces.extend(size.tolist())
        before.extend(raw.tolist());after.extend(z.tolist())
        avg=float(np.mean(xyz[:,2]))
        out.append(dict(index=i,raw_p95=float(np.percentile(raw,95)),p95=float(np.percentile(z,95)),
            max=float(np.max(z)),rms=float(np.sqrt(np.mean(z**2))),depth_mm=avg,
            ruler_median_abs_pct=float(np.median(size)),ruler_p95_abs_pct=float(np.percentile(size,95))))
    def stats(z):
        return dict(median=float(np.median(z)),p95=float(np.percentile(z,95)),worst=float(np.max(z)),
            rms=float(np.sqrt(np.mean(np.square(z)))))
    return dict(per_pose=out,n=len(after),raw_y_px=stats(before),rect_y_px=stats(after),
                board_span_pct=stats(spaces))
def calibration(key,pitch,height,commit):
    d,views,test,source=read(key)
    stats=describe(views)
    print("VGA RAW",len(views),"fit",len(test),"held out",stats,flush=True)
    if pitch is None:
        need(not commit,"pitch required")
        return
    need(math.isfinite(pitch) and 3.<pitch<80.,'measured pitch in mm')
    if height is not None:need(math.isfinite(height) and abs(height/7./pitch-1.)<=.012,"pitch disagreement")
    need(len(test)>=4,"minimum is twenty usable poses")
    if commit:need(not (d/"fit.json").exists(),"a fit already exists")
    v=solve(views,pitch)
    print("FIT",v["train"],"excluded",v["excluded_fit"],"rms",v["rms"],"B",v["baseline_mm"],"f",v["fx"])
    print("MONO",v['mono_rms'],"K",np.diag(v["K1"])[:2],np.diag(v["K2"])[:2],"norms",np.round(v["T"],4).ravel())
    if not commit:return
    need(27.5<=v['baseline_mm']<=33. and 0<=v['rms']<=.35 and 300<v['fx']<1400 and
         0<=np.max(v['errors'])<=.65 and np.asarray(v['T'])[0,0]<0.,"fit gate")
    need(read(key)[-1]==source,"changing dataset")
    v.update(session=key,heldout=len(test),source_mode="pg200_osc9_raw_corners",width_10_mm=10*pitch,
             height_7_mm=height,receipts=source,runner=digest(Path(__file__)),
             dependencies=dict(camera=digest(Path(cp.__file__)),opencv=cv2.__version__),
             saved_photos=0)
    save(d/"fit.json",v)
    fit_hash=digest(d/"fit.json")
    print("FROZEN",fit_hash,flush=True)
    report=checks(v,test)
    valid=report['rect_y_px']['p95']<=.5
    v.update(valid=valid,fit_sha256=fit_hash,p95_vertical_px=report['rect_y_px']['p95'],checks=report)
    save(d/"heldout.json",dict(accepted=valid,fit_sha256=fit_hash,**report))
    print("BEFORE",report['raw_y_px'],"AFTER",report['rect_y_px'],"board-only",report['board_span_pct'])
    need(valid,"held-out vertical error too high")
    cp.validated_camera(v)
    save(d/"calib_640x480.json",v)
    print("APPROVED RAW CALIBRATION",digest(d/"calib_640x480.json"))
    for rows in (16,32,64,128,256):
        try:_,meta,cam=cp.build(v,epoch=90,buf_rows=rows)
        except ValueError as exc:
            if not str(exc).startswith("ring_too_short"):raise
        else:
            print("MINIMUM BUFFER",meta['min_buffer_rows'],"chosen",rows,"overlap",meta['overlap'])
            break
if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("session")
    ap.add_argument("--width10-mm",type=float)
    ap.add_argument("--height7-mm",type=float)
    ap.add_argument("--seal",action="store_true")
    a=ap.parse_args()
    calibration(a.session,a.width10_mm/10. if a.width10_mm is not None else None,a.height7_mm,a.seal)

