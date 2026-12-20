"""Current-frame geometric foreground. Receives FPGA measurements, no scene hints or files.

A plane in camera space projects to an affine disparity field. Broad support, elevation
and spatially coherent stereo observations separate a parcel from its support plane.
Returns the centroid of a visible surface, NOT the centre or dimensions of a cuboid.
"""
import time
from functools import lru_cache
from workstation_depth_v9 import np,cv2
from udp_contest_v9 import reliable
from contest_geometry_v9 import camera_ok


def mad(v):
    return float(1.4826*np.median(abs(v-np.median(v))))


@lru_cache(maxsize=4)
def geometry(h,w,fx,fy,cx,cy):
    # One point per spatial cell for fitting. No random frame-to-frame jitter.
    step=max(5,int(round((h*w/3400.)**.5)))
    y,x=np.mgrid[step//2:h:step,step//2:w:step]
    x,y=x.ravel(),y.ravel()
    rays=np.stack(((x-cx)/fx,(y-cy)/fy,np.ones_like(x)),axis=1)
    weight=.65+.6*(y>h*.56)+.2*(abs(x-cx)>.33*w)
    return (y,x),rays,weight


def plane(q,c,cam):
    """Robust support in disparity units. An unsupported scene should not produce an ROI."""
    h,w=q.shape
    fx,fy,cx,cy,base,dcx=(float(cam[k]) for k in ("fx","fy","cx","cy","baseline_mm","d_cx"))
    fb=fx*base
    idx,rays,weights=geometry(h,w,fx,fy,cx,cy)
    codes=q[idx]
    d=codes.astype("d")/64.-dcx
    used=reliable(codes,c[idx])&(d>fb/9000)&(d<fb/135)
    a,d,weight=rays[used],d[used],weights[used]
    if len(d)<max(70,.07*len(rays)):raise ValueError("no_stereo_support")
    triplets=np.random.default_rng(741).integers(len(d),size=(144,3))
    ij=triplets[np.abs(np.linalg.det(a[triplets]))>.008]
    if not len(ij):raise ValueError("support_span")
    models=np.linalg.solve(a[ij],d[ij,None])[:,:,0]
    norm=np.linalg.norm(models,axis=1)
    # Camera y points down. An upright wall or a box face cannot be the tabletop.
    plausible=(models[:,1]>.12*norm)&(models[:,2]>.04*norm)&(abs(models[:,0])<.55*norm)
    models=models[plausible]
    if not len(models):raise ValueError("no_visible_table")
    tol=np.clip(.008*d,.10,.36)
    stride=max(1,len(a)//750)
    res=np.abs(a[::stride].astype("f")@models.astype("f").T-d[::stride,None].astype("f"))
    votes=np.maximum(0,1-(res/tol[::stride,None])**2)
    p=models[np.argmax(weight[::stride]@votes)]
    for _ in range(4):
        e=a@p-d
        good=abs(e)<tol
        if np.count_nonzero(good)<max(50,.12*len(d)):raise ValueError("too_little_table")
        scale=np.clip(2.6*mad(e[good]),.035,.21)
        wt=weight*good/(1+(e/scale)**2)
        at=a.T*wt
        p=np.linalg.solve(at@a,at@d)
    err=d-a@p
    good=abs(err)<tol
    y,x=idx
    xx,yy=x[used][good],y[used][good]
    if (len(xx)<50 or np.ptp(xx)<w*.42 or np.ptp(yy)<h*.19 or np.count_nonzero(yy>h*.55)<30):
        raise ValueError("no_lower_support")
    magnitude=float(np.linalg.norm(p))
    if not p[1]>.12*magnitude or p[2]<=.04*magnitude:raise ValueError("support_orientation")
    # Estimate noise from verified plane inliers. Negative tails from room depth have zero influence.
    sigma=max(1/64.,mad(err[good]))
    lo,hi=np.quantile(d[good],[.01,.99])
    far=max(fb/9000.,lo-max(.16*(hi-lo),.08*lo))
    return p,sigma,far,int(len(xx)),fb/magnitude


def corroborate(disp,table,valid,offset,pair):
    """Does measured stereo explain local contrast better than the background?
    Flat texture is not enough to disprove a surface. No disparity is re-estimated.
    """
    l,r=pair
    y,x=np.indices(disp.shape,dtype="f")*2
    a=l[::2,::2].astype("f")
    def diff(d):
        u=x-d-np.float32(offset)
        m=cv2.remap(r,u,y,cv2.INTER_LINEAR,borderMode=cv2.BORDER_REPLICATE)
        return a-m
    desk_err=diff(table)
    witness=valid&(np.abs(disp-table)<.13)
    witness=desk_err[::6,::6][witness[::6,::6]]
    bias=float(np.median(witness)) if len(witness)>32 else 0.
    strength=(np.abs(desk_err-bias)-np.abs(diff(disp)-bias)).clip(-28,28)
    votes=cv2.blur(strength*valid,(3,3))
    texture=cv2.blur(np.abs(cv2.Sobel(a,-1,1,0,ksize=3)),(3,3))*.125
    return (votes>.33)|(texture<1.5)


def locate(q,conf,cam,pair=None):
    t=time.perf_counter()
    camera_ok(cam)
    if q.shape!=conf.shape or q.ndim!=2 or q.dtype!=np.uint16 or conf.dtype!=np.uint8:raise ValueError("locator_raster")
    h,w=q.shape
    fx,fy,cx,cy,B,offset=(float(cam[k]) for k in ("fx","fy","cx","cy","baseline_mm","d_cx"))
    try:
        p,sigma,far,support,b=plane(q,conf,cam)
        step=2
        u=(np.arange(0,w,step,dtype="f")-cx)/fx
        v=(np.arange(0,h,step,dtype="f")-cy)/fy
        table=u[None,:]*np.float32(p[0])+v[:,None]*np.float32(p[1])+np.float32(p[2])
        codes=q[::step,::step]
        disp=codes.astype("f")*(1/64.)-np.float32(offset)
        delta=disp-table
        reliable_q=reliable(codes,conf[::step,::step])&(disp>max(far,fx*B/4500))&(disp<fx*B/135)
        # Do not infer samples across holes. Smoothed masks are only for connectivity.
        above=reliable_q&(table>.25)&(delta>max(.048,3.0*sigma))&(delta>.002*disp)
        normal=-p/np.linalg.norm(p)
        if pair is not None:
            if len(pair)!=2 or any(a.shape!=q.shape or a.dtype!=np.uint8 for a in pair):
                raise ValueError("rectified_pair_shape")
            # A subpixel separation may have less photometric gain than one
            # quantization step. Let geometry arbitrate in that regime.
            above&=(delta<=1.)|corroborate(disp,table,reliable_q,offset,pair)
        mass=cv2.boxFilter(above.astype("u1"),cv2.CV_16U,(3,3),normalize=False,borderType=cv2.BORDER_CONSTANT)
        clean=(mass>=4).astype("u1")
        clean=cv2.morphologyEx(clean,cv2.MORPH_CLOSE,np.ones((3,3),"u1"))
        cc,labels,stat,_=cv2.connectedComponentsWithStats(clean,8,cv2.CV_32S)
        if cc==1:raise ValueError("empty_desk")
        sx,sy,ww,hh,count=stat[1:].T
        eligible=(ww>=4)&(hh>=4)&(count>=24)&(count<.48*clean.size)&(count>=ww*hh*.16)
        eligible&=(sx>=1)&(sy>=1)&(sx+ww<clean.shape[1]-1)&(sy+hh<clean.shape[0]-1)
        if not eligible.any():raise ValueError("no_bounded_object")
        # A box resting on the table must project to a support point near its
        # own silhouette. h/Z = (d - d_table)/||p||. This disqualifies
        # high-disparity bands projected far away from their supposed footprint.
        yy,xx=np.nonzero(above&(mass>=5))
        owners=labels[yy,xx]
        ratio=delta[yy,xx]/np.linalg.norm(p)
        foot_x=(u[xx]-ratio*normal[0])/(1-ratio*normal[2])*fx+cx
        foot_y=(v[yy]-ratio*normal[1])/(1-ratio*normal[2])*fy+cy
        bounds=stat[owners,:4]*step
        slop=5+np.minimum(13,.10*np.maximum(bounds[:,2],bounds[:,3]))
        stands=(foot_x>=bounds[:,0]-slop)&(foot_y>=bounds[:,1]-slop)&(
            foot_x<=bounds[:,0]+bounds[:,2]+slop)&(foot_y<=bounds[:,1]+bounds[:,3]+slop)
        hits=np.bincount(owners[stands],minlength=cc)[1:]
        eligible&=hits>=np.maximum(12,.25*count)
        if not eligible.any():raise ValueError("unsupported_footprint")
        i=np.argmax(hits*eligible)
        x0,y0,x1,y1=map(int,(sx[i],sy[i],sx[i]+ww[i],sy[i]+hh[i]))
        # Footprint support is a component test. It should not truncate an
        # accepted object's lower edge by re-clipping every measured point.
        core=owners==i+1
        y,x=yy[core],xx[core]
        if len(x)<max(15,.22*count[i]):raise ValueError("weak_surface")
        dep=disp[y,x]
        z50=np.median(dep)
        keep=np.abs(dep-z50)<=max(5*mad(dep),6*sigma,.012*z50)
        if np.count_nonzero(keep)<max(15,.6*len(x)):raise ValueError("mixed_depth")
        x,y=x[keep],y[keep]
        depth=fx*B/dep[keep]
        X=float(np.mean(u[x]*depth,dtype="d"))
        Y=float(np.mean(v[y]*depth,dtype="d"))
        Z=float(np.mean(depth,dtype="d"))
        y0,x0,y1,x1=y.min(),x.min(),y.max()+1,x.max()+1
        if min(x1-x0,y1-y0)<3:raise ValueError("unsupported_band")
        return dict(found=True,kind="visible_surface",u=cx+fx*X/Z,v=cy+fy*Y/Z,xyz_mm=[X,Y,Z],
            box=[int(x0*step),int(y0*step),int(x1*step-1),int(y1*step-1)],points=int(len(x)),support=support,
            n=normal.tolist(),plane_d=b,plane_disp=p.tolist(),sigma=sigma,ms=(time.perf_counter()-t)*1000)
    except (ValueError,np.linalg.LinAlgError) as exc:
        return dict(found=False,kind="visible_surface",reason=str(exc),ms=(time.perf_counter()-t)*1000)
