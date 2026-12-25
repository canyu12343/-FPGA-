"""Experimental observed-surface cuboid. Passive stereo and pinhole geometry only.
A free-standing trial. No field or holdout scores are used here. Millimetres.
"""
from functools import lru_cache
import numpy as np
import cv2
from scipy.optimize import least_squares
from metrology_v6 import canonicalize_pair
from plane_model_v7 import rays_for,mad
from surface_geometry_v7 import select_support_plane
from silhouette_v71 import rot,project
from plane_alignment_v9 import adjust
from contour_likelihood_v9 import levels,oriented
from desk_contrast_v9 import changed_region
from contour_psf_v9 import refine_psf


@lru_cache(maxsize=2)
def camera_rays(shape,fx,fy,cx,cy):
    rays=rays_for(shape,fx,fy,cx,cy)
    rays.flags.writeable=False
    return rays


def support(rays,d,valid,weights,fb,prior):
    # Use the original ray coordinates. The downsampled grid retains the
    # calibration and perspective, only the density of plane samples changes.
    stride=max(1,min(d.shape)//200)
    sub=np.s_[::stride,::stride]
    base=select_support_plane(rays[sub],d[sub],valid[sub],weights[sub],fb,prior)
    if stride==1:return base
    desk=rays@base["p"]
    margin=np.clip(.007*desk,.10,.35)
    mask=valid&(desk>.25)&(abs(d-desk)<margin)
    sigma=cv2.resize(base["sigma"],d.shape[::-1])
    return {**base,"desk":desk,"sigma":sigma,"mask":mask}


def sensor_contour(mask,plane,d,valid,sd):
    # Foreground and support measurements give one-sided constraints at
    # integer pixel centres. Exclude ambiguous depths and missing returns.
    rim=cv2.morphologyEx(mask.astype("uint8"),cv2.MORPH_GRADIENT,np.ones((3,3),np.uint8)).astype(bool)
    delta=d-plane["desk"]
    inside=rim&valid&(delta>3.5*sd)
    outside=rim&valid&(abs(delta)<2*sd)
    rows,cols=np.nonzero(inside|outside)
    sel=np.s_[::max(1,len(rows)//650)]
    coords=np.stack([cols[sel],rows[sel]],axis=1)
    sign=np.where(inside[rows[sel],cols[sel]],1.,-1.)
    return coords,sign


def sensor_loss(uv,coords,sign):
    hull=cv2.convexHull(uv.astype("f"),returnPoints=False).ravel()
    p=uv[hull]
    t=np.roll(p,-1,axis=0)-p
    dirs=np.stack((-t[:,1],t[:,0]),axis=1)/np.maximum(np.linalg.norm(t,axis=1,keepdims=True),1.e-6)
    depth=np.min(coords@dirs.T-np.sum(dirs*p,axis=1),axis=1)
    return np.minimum(0.,sign*depth)


def photometric_evidence(left,right,dcx,d,plane,valid):
    y,x=np.indices(d.shape,dtype="f")
    def signed_error(disp):
        other=cv2.remap(right,(x-disp-dcx).astype("f"),y,cv2.INTER_LINEAR,
                        borderMode=cv2.BORDER_REPLICATE)
        return left.astype("f")-other
    table=signed_error(plane["desk"])
    bias=float(np.median(table[plane["mask"]]))
    gain=abs(table-bias)-abs(signed_error(d)-bias)
    def box(a):
        return cv2.blur(a.astype("f"),(5,5))
    evidence=box(gain.clip(-20,20)*valid)/np.maximum(.1,box(valid))
    gradient=box(abs(cv2.Sobel(left,cv2.CV_32F,1,0,ksize=3))*.125)
    # When an area has no texture, neither projection can disprove it.
    # A periodic alias, in contrast, is textured and cannot explain more
    # of the observed radiance than the already fitted support.
    return evidence,gradient


def component(plane,d,valid,images=None):
    """Estimate uncertainty from local desk observations, then select an isolated component."""
    h,w=d.shape
    delta=d-plane["desk"]
    residual=delta[plane["mask"]]
    sd=max(1/(64*np.sqrt(12)),mad(residual))
    sigma=plane["sigma"]*sd/max(plane["noise"],1e-6)
    height=plane["d"]*delta/np.maximum(d,.25)
    fg=valid&(delta>3.5*sigma)&(height>2)&(height<.95*plane["d"])&(plane["desk"]>.25)
    if images is not None:
        gain,texture=photometric_evidence(*images,d,plane,valid)
        confirmed=(gain>.6)|(texture<1.5)
        # A candidate with no support in a neighbourhood is not allowed to
        # join otherwise independent depth layers into one component.
        fg &= (cv2.blur(confirmed.astype("f"),(5,5))>.38)
    kernel=cv2.getStructuringElement(cv2.MORPH_CROSS,(3,3))
    blobs=cv2.morphologyEx(fg.astype("uint8"),cv2.MORPH_OPEN,kernel)
    blobs=cv2.morphologyEx(blobs,cv2.MORPH_CLOSE,np.ones((5,5),np.uint8))
    _,labels,stats,_=cv2.connectedComponentsWithStats(blobs,8)
    choices=[]
    for i,(x,y,dx,dy,area) in enumerate(stats[1:],1):
        if min(x,y,w-x-dx,h-y-dy)<4 or min(dx,dy)<5 or area<70:continue
        if area<.1*dx*dy:continue
        choices.append((area,i))
    if not choices:raise ValueError("no_isolated_component")
    _,index=max(choices)
    mask=fg&(cv2.dilate((labels==index).astype("uint8"),kernel)!=0)
    # Reject isolated disparity layer jumps before estimating the extent.
    # Vertical sides and the top remain connected through intermediate depths.
    candidates=height[mask]
    percentiles=np.percentile(candidates,[25,75])
    high=percentiles[1]+max(4*float(np.ptp(percentiles)),.75*percentiles[1])
    mask &= height<high
    return mask,height,sd


def initialize(xy,height,sigma_mm):
    """Footprint using vertical faces at observed depths, and a robust top mode."""
    if len(xy)<50:raise ValueError("sparse_points")
    top=np.percentile(height,99.)
    step=max(sigma_mm,.003*top,.12)
    hist,bins=np.histogram(height,bins=np.arange(0,max(6*step,top+5*step),step))
    peaks=np.convolve(hist,[1.,2.,3.,2.,1.],"same")
    peaks[bins[:-1]<.62*top]=0.
    seed=(np.argmax(peaks)+.5)*step
    group=abs(height-seed)<3*step
    H=np.median(height[group]) if np.count_nonzero(group)>12 else top
    # For a narrow top viewed from the side the most frequent height can
    # belong to the vertical face. Use the supported upper envelope.
    H=max(H,top-2.5*step)
    keep=(height>.08*H)&(height<H+5*step)
    if keep.sum()<40:raise ValueError("no_supporting_surfaces")
    p=xy[keep]
    sub=p[::max(1,len(p)//1600)]
    a=np.deg2rad(np.arange(0.,90.,.5))
    x=np.cos(a)
    y=np.sin(a)
    extent=[]
    for axis in (np.stack((x,y)),np.stack((-y,x))):
        extent.append(np.ptp(np.percentile(sub@axis,[1.,99.],axis=0),axis=0))
    angle=a[np.argmin(extent[0]*extent[1])]
    lo,hi=np.percentile(p@rot(angle),[1.,99.],axis=0)
    size=(hi-lo)/.98
    if min(size)<3 or H<3:raise ValueError("degenerate_seed")
    return np.r_[((lo+hi)*.5)@rot(angle).T,angle,size,H]


def radiometric_region(left,right,dcx,d,valid,plane,sd):
    """Estimate contrast on measured desk and test two polarities.
    Every proposed region needs a *geometric* excess in the same locations.
    Untextured plateaus can connect supported samples, but not seed a result.
    """
    h,w=d.shape
    blur=cv2.GaussianBlur(left.astype("f"),(0,0),max(1.6,h/250))
    sample=blur[plane["mask"]][::7]
    mu=np.median(sample)
    scale=max(2.,mad(sample))
    residual=blur-mu
    delta=d-plane["desk"]
    witness=valid&(delta>1.8*sd)&(plane["desk"]>.25)
    gain,texture=photometric_evidence(left,right,dcx,d,plane,valid)
    witness&=(gain>.5)|(texture<1.5)
    # Connected radiometric plateaus, only as local silhouette proposals.
    options=[]
    for sign in (1,-1):
        field=sign*residual
        bright=(field>max(6.,2.5*scale))
        blobs=cv2.morphologyEx(bright.astype("uint8"),cv2.MORPH_OPEN,np.ones((3,3),np.uint8))
        count,labels,stats,_=cv2.connectedComponentsWithStats(blobs,8)
        supported=np.bincount(labels[witness],minlength=count)
        for i in np.flatnonzero((stats[1:,4]>=70)&(supported[1:]>=25))+1:
            x,y,s,t,area=map(int,stats[i])
            if area<70 or min(x,y,w-x-s,h-y-t)<4 or area<.24*s*t:continue
            sl=np.s_[y:y+t,x:x+s]
            region=labels[sl]==i
            evidence=witness[sl]&region
            k=evidence.sum()
            if k<max(25,.04*area):continue
            contrast=np.median(field[sl][region])
            # Reject bright spots consisting mostly of photometrically
            # uninformative or unsupported returns.
            merit=k*(k/area)**.5*min(5.,contrast/scale)*np.sqrt(area/(s*t))
            ey,ex=np.nonzero(evidence)
            pos=np.argmin((ey-np.median(ey))**2+(ex-np.median(ex))**2)
            options.append((merit,sign,y+int(ey[pos]),x+int(ex[pos]),contrast,x,y,s,t))
    if not options:raise ValueError("no_radiometric_region")
    merit,sign,row,col,contrast,x,y,s,t=max(options)
    pad=max(16,min(s,t)//2)
    a,b,c,e=max(0,y-pad),min(h,y+t+pad),max(0,x-pad),min(w,x+s+pad)
    sub=np.s_[a:b,c:e]
    field=sign*residual[sub]
    # Half-contrast contour, then a single connected component containing
    # the most central geometric witness of the selected region.
    selected=cv2.morphologyEx((field>.5*contrast).astype("uint8"),cv2.MORPH_CLOSE,np.ones((3,3),np.uint8))
    _,label,stats,_=cv2.connectedComponentsWithStats(selected,8)
    idx=label[row-a,col-c]
    if not idx:raise ValueError("weak_step")
    x0,y0,s0,t0,area=stats[idx]
    if (area<80 or area<.35*s0*t0 or min(x0,y0,e-c-x0-s0,b-a-y0-t0)<1
            or min(s0,t0)<6):raise ValueError("fragmented_shape")
    region=np.zeros_like(valid)
    region[sub]=label==idx
    return region,sign,float(contrast)


def contour_box(rays,region,plane,basis,H):
    """Support function of a perspective extrusion. Along each table direction
    a ray intersects the footprint somewhere between floor and roof.
    The two limiting extrema are reached at opposite ends of that segment.
    """
    inside=cv2.erode(region.astype("uint8"),np.ones((3,3),np.uint8)).astype(bool)
    edge=rays[region&~inside].astype(float)
    denom=-(edge@plane["n"])
    if len(edge)<20 or min(denom)<.01:raise ValueError("horizon")
    unit=(edge@basis)/denom[:,None]
    b=plane["d"]
    angles=np.deg2rad(np.arange(0,90,.5))
    X,Y=np.cos(angles),np.sin(angles)
    low=[];high=[]
    for u in (np.stack((X,Y)),np.stack((-Y,X))):
        distance=unit@u
        p,q=np.percentile(distance,[1.,99.],axis=0)
        low.append(np.maximum(b*p,(b-H)*p))
        high.append(np.minimum(b*q,(b-H)*q))
    low=np.array(low);high=np.array(high)
    span=high-low
    area=np.prod(span,axis=0)
    area[np.min(span,axis=0)<3]=np.inf
    if not np.isfinite(area).any():raise ValueError("unresolved_interval")
    ix=area.argmin()
    angle=angles[ix]
    center=((low[:,ix]+high[:,ix])*.5)@rot(angle).T
    return np.r_[center,angle,span[:,ix],H]


def propose(left,right,dcx,d,valid,plane,rays,sd,basis,hmap,reference_region=None):
    if reference_region is not None:
        region,polarity=reference_region
    else:
        region,polarity,_=radiometric_region(left,right,dcx,d,valid,plane,sd)
    depth=cv2.distanceTransform(region.astype("uint8"),cv2.DIST_L2,5)
    inside=valid&(depth>min(4.5,.35*depth.max()))
    if inside.sum()<45:raise ValueError("sparse_contour")
    values=hmap[inside]
    b=plane["d"]
    sigma=max(.15,sd*b/np.median(d[inside]))
    # A repeated pattern can create a displaced disparity replica over
    # several percent of a face. Exclude gross depth modes before sizing.
    q1,q3=np.percentile(values,[25.,75.])
    spread=max(2*sigma,q3-q1)
    values=values[(values>q1-2*spread)&(values<q3+2*spread)]
    if len(values)<40:raise ValueError("multimodal_depth")
    mid,upper=np.percentile(values,[50.,95.])
    if upper<=2*sigma or upper>=b*.95:raise ValueError("unclear_top")
    hist,bins=np.histogram(values,bins=np.arange(0,max(6*sigma,upper+4*sigma),sigma))
    mass=np.convolve(hist,[1.,2.,3.,2.,1.],"same")
    mass[bins[:-1]<.5*upper]=0
    peak=(mass.argmax()+.5)*sigma
    top=values[abs(values-peak)<3*sigma]
    if len(top)<10:raise ValueError("no_top_samples")
    H=max(np.median(top),upper-2.5*sigma)
    seed=contour_box(rays,region,plane,basis,H)
    if min(seed[3:])<3:raise ValueError("small_contour")
    keep=region&valid&(abs(hmap)<H+7*sigma)
    if keep.sum()<50:raise ValueError("unsupported_contour")
    return seed,keep,depth[keep],region,polarity


def entrance(q,ray,fb,basis,n,b):
    """Visible half-spaces intersected in inverse depth. Points are interior rays.
    The first surface reached inside the shape has the *smallest* disparity
    among the entering planes. No side point is lifted to the top plane.
    """
    R=rot(q[2])
    center=q[:2]@R
    pred=-(fb/(b-q[5]))*(ray@n)
    axes=basis@R
    for i,c in enumerate(center):
        dist=c-np.sign(c)*q[3+i]*.5
        if c*dist>0:pred=np.minimum(pred,(fb/dist)*(ray@axes[:,i]))
    return pred


def observed_edges(im,uv,band,polarity=0):
    """Search signed intensity steps in projected edge-normal coordinates."""
    hull=cv2.convexHull(uv.astype("f"),returnPoints=False).ravel()
    for i,j in zip(hull,np.roll(hull,-1)):
        base,t=uv[i],uv[j]-uv[i]
        length=np.linalg.norm(t)
        if length<4.5:continue
        normal=np.array([-t[1],t[0]])/length
        f=np.linspace(.15,.85,max(12,min(80,int(length))))
        grid=np.arange(-band,band+.01,.125 if band<=1.5 else .25)
        slope=min(band,.08*length)
        offsets,tilts=np.meshgrid(grid,np.linspace(-slope,slope,11))
        a,b=offsets.ravel(),tilts.ravel()
        pts=base+t*f[:,None]+(a[:,None]+b[:,None]*(f-.5))[:,:,None]*normal
        def gray(offset):
            return cv2.remap(im,(pts+offset*normal).astype("f"),None,cv2.INTER_LINEAR,
                             borderMode=cv2.BORDER_REPLICATE)
        diff=(gray(.625)-gray(-.625)).clip(-110,110)
        if polarity:
            width=min(2.25,.18*length)
            wide=(gray(width)-gray(-width)).clip(-120,120)
            # A printed stripe can be locally sharper than the silhouette.
            # Require the direction toward the inside predicted by the hull.
            response=polarity*(.72*diff+.28*wide)
            score=np.mean(response,axis=1)
        else:
            score=np.abs(np.mean(diff,axis=1))+.25*np.mean(np.abs(diff),axis=1)
        prom=score-np.median(score)
        objective=prom-3*(a/band)**2-(b/max(1.,slope))**2
        best=int(np.argmax(objective))
        if prom[best]<2.0 or abs(a[best])>=band:continue
        if polarity:
            coherent=np.mean(np.sign(response[best]))
            if coherent<.22:continue
        else:
            coherent=abs(np.mean(np.sign(diff[best])))
            if coherent<.35:continue
        select=(abs(a-a[best])<=.50)&(abs(b-b[best])<=.8)
        w=np.exp((objective[select]-objective[best])/max(.5,prom[best]*.10))
        mid=np.average(a[select],weights=w)
        tilt=np.average(b[select],weights=w)
        f=np.array([.15,.50,.85])
        pts=base+t*f[:,None]+(mid+tilt*(f-.5))[:,None]*normal
        yield i,j,f,normal,pts,min(1.,prom[best]/10)*coherent,(polarity or np.sign(diff[best].sum()))


def refine(images,start,basis,n,b,cam,rays,obs,sd,rdist,rim,lock_height=False,polarity=0,scene_levels=None,*,numeric="reference"):
    fx,fy,cx,cy,B,dcx=cam
    fb=fx*B
    q=start.copy()
    mm_px=fb/np.median(obs)/fx
    width=np.r_[max(8,9*mm_px),max(8,9*mm_px),np.deg2rad(10),
                np.maximum(10*mm_px,.28*q[3:5]),max(6,.30*q[5])]
    if scene_levels is not None and not lock_height:
        # A silhouette interval seen obliquely changes by |c|/(b-H) mm
        # for each mm of roof displacement. Do not clamp a thin/standing
        # box to the horizontal extent of an uncertain initial height.
        dz=max(.45*q[5],6.*sd*b/np.median(obs),3*mm_px)
        slope=np.abs(q[:2]@rot(q[2]))/max(1.,b-q[5])
        width[3:5]=np.maximum(width[3:5],dz*slope+4.*mm_px)
        width[:2]=np.maximum(width[:2],.55*dz*np.abs(q[:2])/max(1.,b-q[5])+4.*mm_px)
        width[5]=dz
    lo=q-width
    hi=q+width
    lo[3:]=np.maximum(lo[3:],2.)
    hi[5]=min(hi[5],b-1.)
    if np.any(q<=lo) or np.any(q>=hi):raise ValueError("invalid_bounds")
    sd=max(sd,1/np.sqrt(12)/64)
    # Residual weighting is per *support region*. A large smooth area
    # cannot swamp all independent edges by having more image samples.
    inner=np.flatnonzero(rdist>min(4.5,.28*rdist.max()))
    if len(inner)<50:inner=np.arange(len(rays))
    idx=inner[::max(1,len(inner)//1200)]
    sub,di=rays[idx],obs[idx]
    bands=(3.,1.5,1.) if lock_height else (7.,3.,1.5,1.)
    if scene_levels is not None and not lock_height:
        bands=(12.,7.,4.,3.,1.5,1.)
    for band in bands:
        lines=[]
        for eye,im in enumerate(images):
            pts=project(q,n,b,basis,cam,eye)
            if scene_levels is not None:
                observed=oriented(im,pts,band,polarity,scene_levels[eye],cached=numeric!="reference")
            else:
                observed=observed_edges(im,pts,band,polarity)
            lines.extend((eye,*item) for item in observed)
        # Disagreeing polarity in the two eyes indicates an occlusion
        # or an unrelated interior line. Correspondences stay fixed per solve.
        directions={(e,i,j):s for e,i,j,*_,s in lines}
        lines=[line for line in lines if directions.get((1-line[0],*line[1:3]),line[-1])==line[-1]]
        if len(lines)<5:raise ValueError("no_binocular_lines")
        def deviations(x):
            uv=[project(x,n,b,basis,cam,e) for e in (0,1)]
            err=[]
            for e,i,j,f,norm,tgt,wt,_ in lines:
                proj=uv[e][i]+f[:,None]*(uv[e][j]-uv[e][i])
                err.extend(((proj-tgt)@norm)*wt)
            return np.asarray(err)
        def loss(x):
            de=entrance(x,sub,fb,basis,n,b)-di
            # Bounded influence for occlusions, remaining matcher errors
            # and relief on printed surfaces.
            w=np.sqrt(48/len(de))
            depth=4.*np.tanh(de/(4.*sd))
            reliability=min(1.,1/(np.sqrt(12)*64*sd))
            ray_loss=sensor_loss(project(x,n,b,basis,cam,0),*rim)
            boundary=reliability*.8*np.tanh(ray_loss/.075)
            return np.r_[deviations(x)/.25,w*depth,boundary,.20*(x-start)/width]
        if numeric=="analytic":
            from rigid_kernels_v9 import FixedEdges
            fixed=FixedEdges(lines,n,b,basis,cam,sub,di,sd,rim,start,width,lock_height)
            count=5 if lock_height else 6
            sol=least_squares(fixed.fun,q[:count],jac=fixed.jac,bounds=(lo[:count],hi[:count]),
                              loss="soft_l1",f_scale=1.,x_scale="jac",max_nfev=30)
            q=np.r_[sol.x,start[5]] if lock_height else sol.x
        elif numeric=="cached":
            from rigid_kernels_v9 import FixedProjection
            proj=FixedProjection(lines)
            w=np.sqrt(48/len(di))
            reliability=min(1.,1/(np.sqrt(12)*64*sd))
            def cached(y):
                x=np.append(y,start[5]) if lock_height else y
                l,r=(project(x,n,b,basis,cam,e) for e in (0,1))
                de=entrance(x,sub,fb,basis,n,b)-di
                depth=4.*np.tanh(de/(4.*sd))
                boundary=reliability*.8*np.tanh(sensor_loss(l,*rim)/.075)
                return np.concatenate((proj(l,r)/.25,w*depth,boundary,.20*(x-start)/width))
            count=5 if lock_height else 6
            sol=least_squares(cached,q[:count],bounds=(lo[:count],hi[:count]),loss="soft_l1",f_scale=1.,
                              x_scale="jac",max_nfev=30)
            q=np.r_[sol.x,start[5]] if lock_height else sol.x
        elif lock_height:
            sol=least_squares(lambda y:loss(np.r_[y,start[5]]),q[:5],bounds=(lo[:5],hi[:5]),
                              loss="soft_l1",f_scale=1.,x_scale="jac",max_nfev=30)
            q=np.r_[sol.x,start[5]]
        else:
            sol=least_squares(loss,q,bounds=(lo,hi),loss="soft_l1",f_scale=1.,x_scale="jac",max_nfev=30)
            q=sol.x
    edge_px=float(np.percentile(np.abs(deviations(q)),80))
    depth_err=abs(entrance(q,sub,fb,basis,n,b)-di)
    coverage=float(np.mean(depth_err<3.*sd))
    paired=sum(1 for e,i,j,*_ in lines if e==0 and (1,i,j) in directions)
    cond=float(np.linalg.cond(sol.jac*width[:sol.jac.shape[1]]))
    quiet=bool(sol.success and not sol.active_mask.any() and np.isfinite(cond))
    accept=bool(quiet and paired>=3 and edge_px<.55 and coverage>.60 and cond<350.)
    fit=dict(accepted=accept,converged=quiet,paired=paired,edges=len(lines),p80_px=edge_px,
             support=coverage,condition=cond if np.isfinite(cond) else None,
             depth_p50_px=float(np.median(depth_err)),change_fraction=float(max(abs(q[3:]/start[3:]-1))),
             seed=start.tolist())
    return q,fit


def measure(left,right,disp_q,*,fx,fy,cx,cy,baseline_mm,d_cx=0.,frac=6,conf_u8=None,prior=None,empty_pair=None,numeric="reference"):
    if numeric not in ("reference","analytic","cached"):raise ValueError("numeric_kernel")
    if left.ndim!=2 or left.shape!=right.shape or left.shape!=disp_q.shape:raise ValueError("image_shape")
    if left.dtype!=np.uint8 or right.dtype!=np.uint8 or disp_q.dtype!=np.uint16:
        raise ValueError("expected_U8_U8_U16")
    if conf_u8 is not None and (conf_u8.shape!=left.shape or conf_u8.dtype!=np.uint8):
        raise ValueError("confidence_format")
    if prior is not None:
        prior=np.asarray(prior,dtype=float)
        if prior.shape!=(3,) or not np.isfinite(prior).all() or np.linalg.norm(prior)<1e-6:
            raise ValueError("invalid_plane_prior")
    cam=(fx,fy,cx,cy,baseline_mm,d_cx)
    if not np.isfinite(cam).all() or min(fx,fy,baseline_mm)<=0 or frac not in (4,6):
        raise ValueError("invalid_geometry")
    try:
        if min(left.shape)<480:raise ValueError("diagnostic_resolution")
        d,valid,_,weights=canonicalize_pair(disp_q,frac,d_cx,conf_u8,True)
        if conf_u8 is not None:valid&=(conf_u8&16)==0
        fb=fx*baseline_mm
        valid&=(d>fb/12000)&(d<fb/120)
        rays=camera_rays(d.shape,fx,fy,cx,cy)
        plane=support(rays,d,valid,weights,fb,prior)
        n,b=plane["n"],plane["d"]
        ex=np.cross(n,[1.,0.,0.])
        ex/=np.linalg.norm(ex)
        basis=np.column_stack((ex,np.cross(n,ex)))
        region=None
        polarity=0
        sd=max(1/(np.sqrt(12)*2**frac),mad((d-plane["desk"])[plane["mask"]]))
        hmap=b*(d-plane["desk"])/np.maximum(d,.25)
        # Use the contour intersections when the observed noise exceeds
        # the quantizer floor and backprojection is poorly conditioned.
        reference=None
        reference_info=None
        if empty_pair is not None:
            a,p,reference,reference_info=changed_region((left,right),empty_pair,plane,d,valid,d_cx,sd)
            seed,mask,rad,region,polarity=propose(left,right,d_cx,d,valid,plane,rays,sd,basis,hmap,(a,p))
        elif sd>2/(np.sqrt(12)*2**frac):
            try:
                seed,mask,rad,region,polarity=propose(left,right,d_cx,d,valid,plane,rays,sd,basis,hmap)
            except ValueError:
                region=None
        if region is None:
            mask,hmap,sd=component(plane,d,valid,(left,right,d_cx))
            xy=(rays[mask].astype(float)@basis)*(fb/d[mask,None])
            seed=initialize(xy,hmap[mask],sd*b/np.median(d[mask]))
            rad=cv2.distanceTransform(mask.astype("uint8"),cv2.DIST_L2,5)[mask]
        rr=rays[mask].astype(float)
        obs=d[mask]
        rim=sensor_contour(region if region is not None else mask,plane,d,valid,sd)
        images=(left.astype("f"),right.astype("f"))
        scene_levels=None
        if polarity and region is not None:
            scene_levels=[levels(im,region,e*(np.median(obs)+d_cx),polarity) for e,im in enumerate(images)]
            if None in scene_levels:scene_levels=None
            elif reference is not None:
                scene_levels=[(*pair,ref) for pair,ref in zip(scene_levels,reference)]
        q,info=refine(images,seed,basis,n,b,cam,rr,obs,sd,rad,rim,polarity=polarity,scene_levels=scene_levels,numeric=numeric)
        alignment={}
        try:
            Hphoto,errphoto,alignment=adjust((left,right),q,plane,basis,cam,sd,d,valid)
            # Fit a rigid top only when both plane offsets are independently
            # better localized than one disparity quantization interval's RMS.
            unit=1./(1<<frac)
            alignment["used"]=False
            precise=all(alignment[tag]["std_px"]<=unit/np.sqrt(12) and
                        alignment[tag]["spread"]<=unit for tag in ("floor","top"))
            if precise and errphoto<.03*Hphoto:
                fixed=q.copy()
                fixed[5]=Hphoto
                if region is not None and abs(Hphoto-q[5])*fx*np.median(obs)/fb>1.5:
                    fixed=contour_box(rays,region,plane,basis,Hphoto)
                new,diag=refine(images,fixed,basis,n,b,cam,rr,obs,sd,rad,rim,True,polarity,scene_levels,numeric=numeric)
                if diag["converged"] and diag["p80_px"]<=max(.40,info["p80_px"]):
                    alignment["previous"]=q.tolist()
                    q,info=new,diag
                    alignment["used"]=True
        except ValueError as exc:
            alignment["reject"]=str(exc)
        if reference is not None:
            try:
                locked=bool(alignment.get("used"))
                sigma_H=alignment["sigma_mm"] if locked else None
                estimate,psf=refine_psf(images,reference,reference_info,q,n,b,basis,cam,locked,sigma_H)
                # A fitted silhouette still needs real stereo support. Recheck
                # depth after moving the vertices. Keep both fits in the audit.
                inner=rad>min(4.5,.28*rad.max())
                depth=abs(entrance(estimate,rr[inner],fb,basis,n,b)-obs[inner])
                if len(depth)<40:raise ValueError("PSF_sparse_interior")
                psf["depth_support"]=float(np.mean(depth<3.*sd))
                psf["depth_p50_px"]=float(np.median(depth))
                if psf["depth_support"]<=.60:raise ValueError("PSF_depth_support")
                info["psf"]=psf
                q=estimate
            except (ValueError,np.linalg.LinAlgError) as exc:
                info["psf_reject"]=str(exc)
                info["accepted"]=False
        info["alignment"]=alignment
        info["radiometry"]=None if scene_levels is None else [pair[:2] for pair in scene_levels]
        info["reference"]=reference_info
        info["proposal"]="contour" if region is not None else "depth"
        if region is not None:
            uv=project(q,n,b,basis,cam,0)
            visible=np.zeros_like(left,dtype="uint8")
            polygon=cv2.convexHull(np.rint(uv*16).astype("i"))
            cv2.fillConvexPoly(visible,polygon,1,shift=4)
            ov=(region&(visible>0)).sum()/max(1,(region|(visible>0)).sum())
            info["silhouette_iou"]=float(ov)
            info["accepted"]=bool(info["accepted"] and ov>.75)
        h,w=left.shape
        for e in (0,1):
            uv=project(q,n,b,basis,cam,e)
            if not np.isfinite(uv).all() or np.any(uv<2) or np.any(uv>=[w-2,h-2]):raise ValueError("clipped_hull")
        L,W=sorted(q[3:5],reverse=True)
        H=q[5]
        V=L*W*H
        if not np.isfinite(q).all() or min(L,W,H)<=3:raise ValueError("invalid_dimensions")
        on_top=abs(hmap[mask]-H)<max(.2,3.*sd*b/np.median(obs))
        count=int(on_top.sum())
        projected_width=float(W*np.median(obs)/baseline_mm)
        info["width_px"]=projected_width
        # This is an engineering veto on marginal observations. Raw
        # dimensions and failures always remain in the benchmark denominator.
        reasons=[]
        if not info["accepted"]:reasons.append("geometry")
        if count<20:reasons.append("roof_support")
        if projected_width<5.:reasons.append("underresolved_width")
        if "psf" in info:
            psf=info["psf"]
            z=fb/np.median(obs)
            req=1. if z<750 else 1.5 if z<1500 else 2. if z<2500 else 3.
            if max(psf["sigma_pct"])>req:reasons.append("local_uncertainty")
            if psf["reason"]=="foreshortening":reasons.append("height_ambiguous")
            if not .46<psf["sigma"]<1.6:reasons.append("blur_bound")
        elif not alignment.get("used") and min(L,W)<.25*H:
            reasons.append("thin_side_without_roof")
        info["veto"]=reasons
        publish=not reasons
        return dict(valid=True,publishable=publish,L_mm=L,W_mm=W,H_mm=H,volume_mm3=V,volume_cm3=V/1000,
                    plane_n=n.tolist(),plane_d=float(b),sigma_H_mm=float(mad(hmap[mask][on_top])) if count else None,
                    top_points=count,desk_noise_px=float(sd),fit=info,route="observed_cuboid",
                    center_table_mm=q[:2].tolist(),yaw_rad=q[2],dims_xy_mm=q[3:5].tolist())
    except (ValueError,np.linalg.LinAlgError) as exc:
        return dict(valid=False,publishable=False,reject_reason=str(exc))

