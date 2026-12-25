"""Read-only checkerboard consistency audit in mm. No box or blind images.

Compare three kinds of correspondences: floating-point rectified raw corners,
the same patches after interpolation on the exact Q4 hardware coordinate grid,
and after a floating-map rectifier. Refit calibration without the evaluated
pair. The original screened set can still depend on its members. This is an
influence diagnostic on the same physical board, not an independent scale
standard and not a test of FPGA stereo matching.
"""
import argparse,json,os,sys,re,hashlib
from pathlib import Path
from datetime import datetime
for k in ("OPENBLAS_NUM_THREADS","MKL_NUM_THREADS","OMP_NUM_THREADS","NUMBA_NUM_THREADS"):os.environ[k]="1"
HERE=Path(__file__).resolve()
ROOT=HERE.parents[2]
sys.path.insert(0,str(ROOT/"software/host_pc"))
from calibration_pack_v9 import (np,cv2,validated_camera,optical_map,lut_grid_to_pixel_coords_q4,need,KIT)
OUT=ROOT/"verification/board_test_kit/results_v9"
B3=ROOT/"verification/board_test_kit/results/03_calib_pairs/calib_real.json"
CRIT=(cv2.TERM_CRITERIA_EPS+cv2.TERM_CRITERIA_MAX_ITER,40,1.e-4)
SIZE=(9,6)
ARMS=("ray","float","grid")


def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()


def rel(f):return f.relative_to(ROOT).as_posix()


def read(f):return json.loads(f.read_text(encoding="utf-8-sig"))


def identify(target):
    f=target.resolve(strict=True)
    paths=[HERE,ROOT/"software/host_pc/calibration_pack_v9.py",ROOT/"verification/sim_python/calib_and_lut.py",f]
    if f!=B3:
        need(f.parent.parent==(KIT/"captures").resolve() and f.parent.name.startswith("calib_")
             and re.fullmatch(r"calib_\d+x\d+\.json",f.name),"not_a_calibration_directory")
        audit=KIT/"CAPTURE_AUDIT_REPORT.md"
        need(any(chr(96)+f.parent.name+chr(96) in s and "**PASS**" in s
                 for s in audit.read_text(encoding="utf-8-sig").splitlines()),"calibration_audit")
        paths.append(audit)
    cal=read(f)
    cam=validated_camera(cal)
    if f==B3:
        pair=sorted(t.name for t in f.parent.glob("raw_*_L.png"))
        need((cam["width"],cam["height"])==(160,120),"B3 resolution")
    else:
        pair=cal["used_pairs"]
        need(len(pair)==cal["valid_pairs"] and not cal.get("valid",False)
             and f.name=="calib_%dx%d.json"%(cam["width"],cam["height"]),"unexpected calibration layout")
    need(pair and len(set(pair))==len(pair),"file list")
    for name in pair:
        need(re.fullmatch(("raw" if f==B3 else "pair")+r"_\d+_L\.png",name),"non-calibration input")
        for suffix in ("L","R"):
            p=f.parent/name.replace("_L.png","_"+suffix+".png")
            need(p.resolve(strict=True)==p and not p.is_symlink(),"indirect source")
            paths.append(p)
    return f,cal,cam,pair,{rel(k):sha(k) for k in paths}


def load(p):
    image=cv2.imdecode(np.fromfile(str(p),np.uint8),cv2.IMREAD_GRAYSCALE)
    need(image is not None,"image")
    return image


def corners(im,b3):
    mode=cv2.CALIB_CB_ADAPTIVE_THRESH|cv2.CALIB_CB_NORMALIZE_IMAGE
    if not b3:mode|=cv2.CALIB_CB_FAST_CHECK
    ok,q=cv2.findChessboardCorners(im,SIZE,mode)
    if b3 and not ok:ok,q=cv2.findChessboardCornersSB(im,SIZE,cv2.CALIB_CB_NORMALIZE_IMAGE)
    if not ok:return None
    return cv2.cornerSubPix(im,q,(5,5),(-1,-1),CRIT)


def select(f,names,shape,board):
    good=[]
    missed={}
    for name in names:
        imgs=[load(f.parent/name.replace("_L.png","_"+k+".png")) for k in ("L","R")]
        need(all(im.shape==shape[::-1] for im in imgs),"wrong image size")
        pts=[corners(im,f==B3) for im in imgs]
        if any(c is None for c in pts):
            missed[name]="corners";continue
        l,r=pts
        a=l[8,0]-l[0,0];b=r[8,0]-r[0,0]
        dot=(a@b)/(np.linalg.norm(a)*np.linalg.norm(b)+1.e-9)
        if f==B3 and (dot<.98 or np.std(l[:,0,1]-r[:,0,1])>.5):
            missed[name]="orientation_or_raw_y";continue
        need(dot>=.70,"orientation")
        good.append((name,board,l,r))
    if f==B3:
        # Only reproduce the pre-existing B3 filter. No per-error filtering
        # occurs later. Excluded source names remain in the receipt.
        stats=[]
        for eye in (2,3):
            _,K,D,rv,tv=cv2.calibrateCamera([board]*len(good),[a[eye] for a in good],shape,None,None)
            stats.append([np.sqrt(np.mean(np.sum((r[eye]-cv2.projectPoints(
                board,rv[k],tv[k],K,D)[0])**2,axis=2))) for k,r in enumerate(good)])
        drops=[x[0] for i,x in enumerate(good) if max(z[i] for z in stats)>.70]
        if len(good)-len(drops)>=8:
            missed.update({k:"original_filter" for k in drops})
            good=[x for x in good if x[0] not in missed]
    return good,missed


def fit(pairs,shape):
    pts,l,r=[[p[i] for p in pairs] for i in (1,2,3)]
    _,k,a,*_=cv2.calibrateCamera(pts,l,shape,None,None)
    _,m,c,*_=cv2.calibrateCamera(pts,r,shape,None,None)
    rms,k,a,m,c,R,T,_,_=cv2.stereoCalibrate(pts,l,r,k,a,m,c,shape,criteria=CRIT,flags=cv2.CALIB_FIX_INTRINSIC)
    U,V,P,Q,*_=cv2.stereoRectify(k,a,m,c,shape,R,T,alpha=0)
    return dict(K1=k,D1=a,K2=m,D2=c,R1=U,R2=V,P1=P,P2=Q),float(rms)


def images(im,cal,eye,shape):
    # Equivalent Q4 address interpolation and 4-tap integer weighted intensity
    # of grid_lut_interp + remap_bilinear. No nearest-neighbour edge extension.
    grid,_,valid=optical_map(cal,shape,eye)
    sx,sy=lut_grid_to_pixel_coords_q4(grid,*shape)
    x,ax=np.divmod(sx[valid].astype(np.int32),16)
    y,ay=np.divmod(sy[valid].astype(np.int32),16)
    a=im.astype(np.int32)
    row=lambda yt:a[yt,x]*(16-ax)+a[yt,x+1]*ax
    out=np.zeros_like(im)
    out[valid]=(row(y)*(16-ay)+row(y+1)*ay+128)//256
    K,D,R,P=[np.asarray(cal[k+str(eye)],float) for k in "KDRP"]
    u,v=cv2.initUndistortRectifyMap(K,D,R,P,shape,cv2.CV_32FC1)
    # Use float weights for the image control as cv2.remap normally discretizes
    # the interpolation phase. Limit both to the common legal address region.
    ok=(u>=0)&(u<im.shape[1]-1)&(v>=0)&(v<im.shape[0]-1)
    X,Y=np.floor(u[ok]).astype(int),np.floor(v[ok]).astype(int)
    p=u[ok]-X;t=v[ok]-Y
    on=lambda yy:a[yy,X]*(1.-p)+a[yy,X+1]*p
    control=np.zeros_like(im)
    control[ok]=np.floor(on(Y)*(1.-t)+on(Y+1)*t+.5)
    return {"grid":out,"float":control},cv2.erode((ok&valid).astype("u1"),np.ones((15,15),"u1"),borderValue=0)


def points(folder,pair,cal,shape):
    out={k:[] for k in ARMS}
    usable=np.ones(54,bool)
    for eye in (1,2):
        K,D,R,P=[np.asarray(cal[k+str(eye)],float) for k in "KDRP"]
        src=pair[1+eye]
        ideal=cv2.undistortPoints(src,K,D,R=R,P=P)
        out["ray"].append(ideal[:,0].astype(float))
        raw=load(folder/pair[0].replace("_L.png","_"+("L" if eye==1 else "R")+".png"))
        variants,mask=images(raw,cal,eye,shape)
        x,y=np.rint(ideal[:,0]).astype(int).T
        inside=(x>=0)&(x<shape[0])&(y>=0)&(y<shape[1])
        inside[inside]&=mask[y[inside],x[inside]].astype(bool)
        usable&=inside
        for arm,image in variants.items():
            guess=ideal.copy()
            guess[~inside]=np.nan
            if inside.any():guess[inside]=cv2.cornerSubPix(image,ideal[inside].copy(),(5,5),(-1,-1),CRIT)
            out[arm].append(guess[:,0].astype(float))
    return out,usable


def rectified(points,cal,keep):
    l,r=points
    P,Q=cal["P1"],cal["P2"]
    f,g,cx,cy=P[0,0],P[1,1],P[0,2],P[1,2]
    fb=-Q[0,3]
    d=l[:,0]-r[:,0]-(cx-Q[0,2])
    dy=l[:,1]-r[:,1]
    use=keep&np.isfinite(d)&np.isfinite(dy)&(d>0)
    if use.sum()<12:raise ValueError("not enough corresponding corners")
    rays=np.column_stack(((l[:,0]-cx)/f,(l[:,1]-cy)/g,np.ones(len(l))))
    t=rays[use]
    disp=d[use]
    w=np.ones(len(t))
    for _ in range(6):
        p=np.linalg.solve(t.T@(t*w[:,None]),t.T@(disp*w))
        e=disp-t@p
        s=max(1.e-4,1.4826*np.median(abs(e-np.median(e))))
        w=1./(1.+(e/(2.5*s))**2)
    fit=t@p
    if np.min(fit)<=0:raise ValueError("degenerate board")
    def lengths(di):
        xyz=np.full_like(rays,np.nan)
        xyz[use]=t*(fb/di[:,None])
        cells=xyz.reshape(6,9,3)
        u=np.linalg.norm(cells[:,0]-cells[:,-1],axis=1)
        v=np.linalg.norm(cells[0]-cells[-1],axis=1)
        widths=u[np.isfinite(u)];heights=v[np.isfinite(v)]
        if min(len(widths),len(heights))<2:raise ValueError("not enough opposing endpoints")
        return [float(np.median(widths)),float(np.median(heights))]
    return dict(used=int(np.sum(use)),center_depth_mm=float(np.median(fb/fit)),
                raw_mm=lengths(disp),plane_mm=lengths(fit),p95_dy_px=float(np.percentile(abs(dy[use]),95)),
                median_signed_y_px=float(np.median(dy[use])),residual_disp_p95_px=float(np.percentile(abs(disp-fit),95)))


def case(folder,held,cal,shape):
    points_by_arm,visible=points(folder,held,cal,shape)
    p,q=cal["P1"],cal["P2"]
    B=-q[0,3]/q[0,0]
    obj=dict(pair=held[0],baseline_mm=float(B),fx=float(p[0,0]),fb=float(-q[0,3]),
             outside=int((~visible).sum()),measures={})
    for key,t in points_by_arm.items():
        try:obj["measures"][key]=rectified(t,cal,visible)
        except (ValueError,np.linalg.LinAlgError) as e:obj["measures"][key]=dict(rejected=str(e))
    ok=visible
    if np.any(ok):
        for variant in ("float","grid"):
            offsets=[v[ok,0]-u[ok,0] for u,v in zip(points_by_arm["ray"],points_by_arm[variant])]
            obj[variant+"_horizontal_shift_p95_px"]=float(np.percentile(abs(offsets[0]-offsets[1]),95))
    return obj


def stats(rows,truth):
    def trio(a):
        return np.percentile(a,[50,95,100]).tolist() if len(a) else None
    summary={}
    for key in ARMS:
        allm=[x["measures"][key] for x in rows]
        good=[t for t in allm if "rejected" not in t]
        row=dict(usable=len(good),total=len(rows),vertical_p95=trio([t["p95_dy_px"] for t in good]))
        for method in ("raw","plane"):
            a=np.array([t[method+"_mm"] for t in good]).reshape(-1,2)
            errors=100*(a/np.asarray(truth)-1.)
            row[method+"_absolute_worst_pct"]=trio(np.max(abs(errors),axis=1))
            row[method+"_signed_axis_pct"]=np.median(errors,axis=0).tolist() if len(errors) else None
        summary[key]=row
    return summary


def evaluate(f):
    f,known,camera,names,sign=identify(f)
    shape=(camera["width"],camera["height"])
    pitch=float(known["square_mm"])
    board=np.zeros((54,3),np.float32)
    board[:,:2]=np.mgrid[0:9,0:6].T.reshape(-1,2)*pitch
    good,excluded=select(f,names,shape,board)
    need(len(good)==known["valid_pairs"] and len(good)>=9,"cannot reproduce calibration subset")
    cal,rms=fit(good,shape)
    need(abs(rms-known["rms_stereo_px"])<.0001 and all(
        np.allclose(cal[n],np.asarray(known[n]),atol=1.e-5,rtol=1.e-7) for n in cal),"calibration mismatch")
    nominal=[8.*pitch,5.*pitch]
    rows={"same_set":[],"leave_one_out":[]}
    for i,r in enumerate(good):
        rows["same_set"].append(case(f.parent,r,cal,shape))
        other,err=fit(good[:i]+good[i+1:],shape)
        rows["leave_one_out"].append(dict(case(f.parent,r,other,shape),fit_rms_px=err))
        print(i+1,r[0],flush=True)
    need(identify(f)[-1]==sign,"changed input")
    stats_by_case={k:stats(rs,nominal) for k,rs in rows.items()}
    return dict(source=rel(f),files=sign,version=cv2.__version__,shape=shape,raw_pairs=len(names),
           usable_pairs=len(good),excluded=excluded,spans_mm=nominal,fit_rms_px=rms,fit_baseline_mm=camera["baseline_mm"],
           peer_scale_verified=False,hardware_stereo=False,external_blind=False,rows=rows,stats=stats_by_case)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--calibration",type=Path,default=B3)
    p.add_argument("--check",type=Path)
    args=p.parse_args()
    if args.check:
        r=read(args.check)
        f=ROOT/r["source"]
        a=identify(f)
        need(a[-1]==r["files"] and r["spans_mm"]==[8*a[1]["square_mm"],5*a[1]["square_mm"]],"files")
        need(r["usable_pairs"]==a[1]["valid_pairs"] and
             all(len(arr)==r["usable_pairs"] and stats(arr,r["spans_mm"])==r["stats"][kind]
                 for kind,arr in r["rows"].items()),"summary")
        target=args.check
    else:
        r=evaluate(args.calibration)
        target=OUT/("metric_scale_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+".json")
        with target.open("x",encoding="utf-8") as f:json.dump(r,f,allow_nan=False,indent=2)
    print("PASS",target,sha(target))
    print(r["usable_pairs"],"/",r["raw_pairs"])
    for k,v in r["stats"].items():print(k,{name:np.round(row["plane_absolute_worst_pct"],4).tolist()
            if row["usable"] else None for name,row in v.items()})

