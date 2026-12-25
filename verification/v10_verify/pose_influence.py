"""Conditional sensitivity to one missing calibration pose, offline only.

Defaults to historical B3. Optional inputs are previously generated audited
field calibrations or a V8 VGA calibration with its saved training bursts. A
V8 held-out frame is not loaded. A review is optional and must match the
resolution and calibration; it never changes the estimated geometry.
"""
import argparse,hashlib,json,re,sys
from train_io import get,sha,store,ROOT,OUT,Path,np,cv2,require,stamp
from calibration_rays import lens,params,jackknife,audit
from test_calibration_rays import target
from calibration_pack_v9 import validated_camera
import metric_scale as old

def calibration_rows(path):
    f,cal,cam,names,sign=old.identify(path)
    shape=cam["width"],cam["height"]
    board=np.zeros((54,3),np.float32)
    board[:,:2]=np.mgrid[0:9,0:6].T.reshape(-1,2)*float(cal["square_mm"])
    good,dropped=old.select(f,names,shape,board)
    require(len(good)==cal["valid_pairs"] and len(good)>=9,"inconsistent calibration subset")
    def unchanged():
        require(old.identify(path)[-1]==sign,"calibration files changed")
    return cal,good,dropped,shape,sign,unchanged,old.fit

def v8fit(pairs,shape):
    # Same OpenCV calls and termination criteria as the original VGA fitter.
    pts,l,r=[[p[i] for p in pairs] for i in (1,2,3)]
    _,k,a,*_=cv2.calibrateCamera(pts,l,shape,None,None)
    _,m,c,*_=cv2.calibrateCamera(pts,r,shape,None,None)
    rms,k,a,m,c,R,T,_,_=cv2.stereoCalibrate(pts,l,r,k,a,m,c,shape,flags=cv2.CALIB_FIX_INTRINSIC)
    U,V,P,Q,*_=cv2.stereoRectify(k,a,m,c,shape,R,T,flags=cv2.CALIB_ZERO_DISPARITY,alpha=0)
    return dict(K1=k,D1=a,K2=m,D2=c,R1=U,R2=V,P1=P,P2=Q),float(rms)

def v8_rows(path,parent,grid):
    from calibrate_v8 import read_burst,SIZE
    root=parent.resolve(strict=True)
    cfg=get(path)
    c=validated_camera(cfg)
    require(cfg.get("valid") is True and cfg.get("size")==list(SIZE) and grid[0]>=3 and grid[1]>=3,"bad_vga")
    model=np.zeros((np.prod(grid),3),np.float32)
    model[:,:2]=np.mgrid[:grid[0],:grid[1]].T.reshape(-1,2)*float(cfg["square_mm"])
    good=[]
    baseline=sha(path)
    sign={"calibration":baseline}
    def check(folder,ID):
        require(root in folder.parents and folder.is_dir(),"unrelated calibration input")
        left,right=read_burst(folder)[0]
        require(hashlib.sha256(left.tobytes()+right.tobytes()).hexdigest()==ID,"changed training pair")
        return left,right
    folders={}
    for j,row in enumerate(cfg["poses"]):
        if j%5==4:continue
        folder=Path(row["path"]).resolve(strict=True)
        ID=row["sha256"]
        require(folder not in folders and ID not in folders.values(),"duplicate calibration training pose")
        folders[folder]=ID
        l,r=check(folder,ID)
        result=[cv2.findChessboardCornersSB(a,grid,flags=cv2.CALIB_CB_EXHAUSTIVE|cv2.CALIB_CB_ACCURACY)
                for a in (l,r)]
        require(all(r[0] for r in result),"training corners no longer available")
        a,b=(z[1] for z in result)
        if np.linalg.norm(a-b[::-1])<np.linalg.norm(a-b):b=b[::-1].copy()
        name=f"pose_{j:03}"
        sign[name]=ID
        good.append((name,model,a,b))
    require(len(good)==cfg["train"] and len(cfg["poses"][4::5])==cfg["heldout"],"split changed")
    def unchanged():
        require(sha(path)==baseline,"changed camera")
        for folder,ID in folders.items():check(folder,ID)
    return cfg,good,{},SIZE,sign,unchanged,v8fit

def refit(cal,pairs,shape,fn):
    data,rms=fn(pairs,shape)
    require(abs(rms-float(cal["rms"] if "size" in cal else cal["rms_stereo_px"]))<1.e-4 and
            all(np.allclose(v,np.asarray(cal[k]),atol=1.e-5,rtol=1.e-7) for k,v in data.items()),
            "nominal calibration is not reproducible")
    base=lens(data)
    alts=[]
    trials=[]
    for i,item in enumerate(pairs):
        row,score=fn(pairs[:i]+pairs[i+1:],shape)
        other=lens(row)
        alts.append(other)
        trials.append(dict(excluded=item[0],rms_px=score,rectified=params(other).tolist()))
    return base,alts,trials,float(rms)

def source_files():
    files=[Path(__file__),Path(__file__).with_name("calibration_rays.py"),
           Path(__file__).with_name("test_calibration_rays.py"), Path(old.__file__),
           ROOT/"software/host_pc/camera_envelope_v9.py",ROOT/"software/host_pc/calibration_pack_v9.py",
           ROOT/"software/host_pc/calibrate_v8.py"]
    return {old.rel(p):sha(p) for p in files}

def samples(cal,shape,base,alts):
    # A geometrical stress object only. No measured box data and no transfer
    # of calibration across resolutions. All test corners must have support.
    historic=shape==(160,120)
    levels=(300,500) if historic else (500,1000,2000,3000)
    dims=(100.,45.,50.) if historic else (150.,75.,45.)
    rays=[]
    for z in levels:
        for off in (-.12,0.,.12):
            center=[z*off,0.,z]
            p=target(center=center,dims=dims)
            try:v=audit(p,base,alts,shape)
            except ValueError as exc:v=dict(rejected=str(exc))
            rays.append(dict(center_mm=center,spans_mm=dims,**v))
    return rays

def run(path,parent=None,grid=(9,6)):
    path=path.resolve(strict=True)
    src=source_files()
    cal,pairs,skip,shape,sign,unchanged,fn=(v8_rows(path,parent,grid) if parent else calibration_rows(path))
    base,alts,trials,rms=refit(cal,pairs,shape,fn)
    par=params(base)
    table=jackknife([params(v)-par for v in alts])
    rays=samples(cal,shape,base,alts)
    unchanged()
    require(src==source_files() and len(rays)>0,"changed code")
    profile=lambda a:{k:v.tolist() for k,v in a.items()}
    return dict(conditional=True,physical_box=False,source_files=src,calibration_files=sign,calibration=sha(path),
                opencv=cv2.__version__,numpy=np.__version__,nominal_rms_px=rms,shape=shape,n=len(alts),excluded=skip,
                camera_params=["fx","fy","cx","cy","B_mm","delta_cx"],camera=par.tolist(),
                camera_change=table,nominal=profile(base),folds=[profile(a) for a in alts],trials=trials,stress=rays)

if __name__=="__main__":
    cmd=argparse.ArgumentParser(description=__doc__)
    cmd.add_argument("--calibration",type=Path,default=old.B3)
    cmd.add_argument("--v8-training-root",type=Path)
    cmd.add_argument("--grid",type=int,nargs=2,default=(9,6))
    cmd.add_argument("--check",type=Path)
    opts=cmd.parse_args()
    obj=run(opts.calibration,opts.v8_training_root,tuple(opts.grid))
    print("reference",obj["shape"],obj["n"],round(obj["nominal_rms_px"],5),
          "camera change",obj["camera_change"]["worst"],flush=True)
    for v in obj["stress"]:
        if "rejected" in v:print(v["center_mm"],"rejected",v["rejected"])
        else:print(v["center_mm"],round(v["max_centroid_shift_mm"],4),
            [round(x,4) for x in v["axes_pct"]["worst"]],round(v["max_vertical_px"],4))
    if opts.check:
        require(get(opts.check)==json.loads(json.dumps(obj)),"changed numerical results")
        print("PASS",opts.check,sha(opts.check))
    else:
        dest=OUT/("influence_"+stamp()+".json")
        print(dest,store(dest,obj))
