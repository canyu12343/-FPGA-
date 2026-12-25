"""Physical unit and epipolar error from the hardware address grid alone.

No patterns, ground-truth depths or held-out images are matched. The archived
B3 calibration is a read-only diagnostic. The other cameras are analytical,
not scalings or replacements for an actual 640x480 or 1280x720 calibration.
"""
from metric_scale import (np,cv2,need,sha,read,rel,B3,OUT,ROOT,datetime,Path,argparse,json,validated_camera)
from rect_grid_v9 import OPTIONS,BASE,make_grid,expand,limits,lut_grid_to_pixel_coords_q4
HERE=Path(__file__).resolve()


def inputs():
    paths=[HERE,B3,ROOT/"software/host_pc/rect_grid_v9.py",ROOT/"software/host_pc/calibration_pack_v9.py",
        HERE.with_name("test_rect_grid.py"),HERE.with_name("metric_scale.py"),
        ROOT/"verification/sim_python/calib_and_lut.py",ROOT/"hardware/fpga_core/grid_lut_interp.v",ROOT/"hardware/fpga_core/remap_bilinear.v"]
    return {rel(f):sha(f) for f in paths}


def optics(tag):
    if tag=="B3":
        a=read(B3)
        cam=validated_camera(a)
        w,h=cam["width"],cam["height"]
        need((w,h)==(160,120),"not B3")
        return (w,h),[(tuple(np.array(a[k+str(i)],dtype="d") for k in ("K","D","R","P"))) for i in (1,2)]
    w,h={"VGA":(640,480),"HD":(1280,720)}[tag]
    s=w/640
    f=612.*s
    center=np.array([w*.50-.5,h*.50-.5])
    v=[]
    for eye in range(2):
        sign=eye*2-1
        K=np.array([[f+s*sign*6.,0,center[0]+s*sign*6.],[0.,f-s*sign*3.,center[1]-s*sign*4.],[0.,0.,1.]])
        D=np.array([-.14+.02*sign,.035,-.001,.0008*sign,-.004])
        R=cv2.Rodrigues(np.radians([-.45*sign,.9*sign,-.65]))[0]
        P=np.array([[f,0.,center[0],-f*30.397*eye],[0.,f,center[1],0.],[0.,0.,1.,0.]])
        v.append((K,D,R,P))
    return (w,h),v


def info(a):
    a=np.asarray(a)
    need(a.size>0 and np.isfinite(a).all(),"missing rays")
    return dict(mean=float(a.mean()),rms=float(np.sqrt(np.mean(a*a))),abs_p99=float(np.quantile(abs(a),.99)),
                maximum=float(abs(a).max()))


def rays(opt,shape,mode):
    K,D,R,P=opt
    w,h=shape
    x,y=cv2.initUndistortRectifyMap(K,D,R,P,shape,cv2.CV_32FC1)
    grid=make_grid(x,y,mode)
    a,b=expand(grid,shape,mode)
    if mode==BASE:
        xq,yq=lut_grid_to_pixel_coords_q4(grid,w,h)
        need(np.array_equal(xq,a) and np.array_equal(yq,b),"incompatible fixed-point address")
    valid,buffer=limits(a,b,mode.frac)
    scale=1<<mode.frac
    usable=(x>=0)&(x<w-1)&(y>=0)&(y<h-1)
    err=np.zeros((h,w,2),"f")
    worst=0.
    for start in range(0,h,36):
        sl=slice(start,start+36)
        r,c=np.nonzero(valid[sl]&usable[sl])
        if not len(r):continue
        r+=start
        def inv(p,t):
            data=np.column_stack((p,t)).astype("d").reshape(-1,1,2)
            return cv2.undistortPointsIter(data,K,D,R,P[:,:3],(3,40,1.e-10)).reshape(-1,2)
        control=inv(x[r,c],y[r,c])
        worst=max(worst,float(np.max(abs(control-np.column_stack((c,r))))))
        err[r,c]=inv(a[r,c]/scale,b[r,c]/scale)-control
    need(worst<.001,"noninvertible lens distortion")
    keep=valid&usable
    return err,keep,dict(nodes=int(grid.shape[0]*grid.shape[1]),max_inverse_residual_px=worst,
        min_word=int(grid.min()),max_word=int(grid.max()),x=info(a[keep]/scale-x[keep]),
        y=info(b[keep]/scale-y[keep]),buffer=buffer)


def sample(tag):
    shape,eyes=optics(tag)
    fx=eyes[0][-1][0,0]
    fb=-eyes[1][-1][0,3]
    dc=eyes[0][-1][0,2]-eyes[1][-1][0,2]
    w,h=shape
    profile={}
    good=np.ones((h,w),bool)
    fields={}
    for name,mode in OPTIONS.items():
        row=[]
        fields[name]=[]
        for e in eyes:
            err,mask,p=rays(e,shape,mode)
            fields[name].append(err)
            row.append(p)
            good&=mask
        ring=3+sum(max(z["buffer"][k] for z in row) for k in ("lookahead","lookback"))
        profile[name]=dict(scheme=vars(mode),eyes=row,ring_rows_min=ring,depths={})
    # Equal image coordinates, unoccluded horizontal plane disparity, linear
    # interpolation of the residual at uR. Nothing is filled at invalid pixels.
    radius=7
    common=cv2.erode(good.astype("u1"),np.ones((2*radius+1,2*radius+1),"u1"),
           borderType=cv2.BORDER_CONSTANT,borderValue=0)>0
    rr,cc=np.nonzero(common)
    # Deterministic coverage, bounded memory. Shared samples across all modes.
    if len(rr)>180000:
        ids=np.random.default_rng(84393).choice(len(rr),size=180000,replace=False)
        rr=rr[ids];cc=cc[ids]
    for z in ((300,500,1000) if w<640 else (500,1000,2000,3000)):
        d=fb/z
        if not 1<=d+dc<=(30 if w<640 else 94):continue
        right=cc-(d+dc)
        x=np.floor(right).astype(int)
        gate=(x>=0)&(x+1<w)
        gate[gate]&=common[rr[gate],x[gate]]&common[rr[gate],x[gate]+1]
        y,u,j=rr[gate],cc[gate],x[gate]
        f=(right[gate]-j)[:,None]
        need(len(y)>100,"very low coverage")
        for name,(l,r) in fields.items():
            err=(1.-f)*r[y,j]+f*r[y,j+1]-l[y,u]
            bias=err[:,0]
            need((d+bias>0.).all(),"invalid range")
            v=profile[name]["depths"]
            v[str(z)]=dict(sites=len(u),nominal_disp_px=float(d),dx_px=info(bias),dy_px=info(err[:,1]),
                      axial_scale_pct=info(100*(d/(d+bias)-1)))
    return dict(size=list(shape),fx=float(fx),baseline=float(fb/fx),measured_calibration=tag=="B3",
                common_sites=int(common.sum()),profiles=profile)


def run():
    before=inputs()
    data={}
    for tag in ("B3","VGA","HD"):
        data[tag]=sample(tag)
        for mode,row in data[tag]["profiles"].items():
            target="300" if tag=="B3" else "3000"
            a=row["depths"][target]
            print(tag,mode,row["ring_rows_min"],a["sites"],
                *(round(a[k]["abs_p99"],6) for k in ("dx_px","dy_px","axial_scale_pct")),flush=True)
    need(inputs()==before,"modified optical model")
    return dict(sources=before,synthetic=["VGA","HD"],calibration_only=["B3"],matcher=False,
        field_verified=False,assumed_displacement=True,images_read=0,opencv=cv2.__version__,results=data)


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("--check",type=Path)
    o=cli.parse_args()
    cv2.setNumThreads(1)
    r=run()
    if o.check:
        target=o.check
        need(read(target)==r,"not the same profile")
    else:
        target=OUT/("optical_grid_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+".json")
        with target.open("x") as f:json.dump(r,f,allow_nan=False,indent=2)
    print("PASS",target,sha(target))

