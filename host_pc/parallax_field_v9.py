"""Test a candidate's predicted relief, not its dimensions, in measured images.

The independent input is an already fitted cuboid and observed support plane.
Compare symmetric image pairs at a pencil of *mid-camera* rays. At strength
zero the whole picture is a print on the desk. Strength one is the box.
Nothing here fills holes or supplies a disparity/depth map to the application.
"""
from workstation_depth_v9 import cv2,np
from raw_surface_v9 import require
from rigid_kernels_v9 import project_jacobian
from silhouette_v71 import rot
from scipy.ndimage import distance_transform_edt, map_coordinates,spline_filter
from plane_model_v7 import mad
from udp_contest_v9 import reliable

METHOD="mid_camera_relief_check_1"


def grid(q,world,shape,eye):
    n,b,basis,cam=world
    fx,fy,cx,cy,B,dcx=cam
    require(eye in (0.,.5,1.) and q.shape==(6,) and np.all(np.isfinite(np.r_[q,n,b,cam]))
        and np.linalg.norm(n)>0 and abs(np.linalg.norm(n)-1)<1e-5 and min(q[3:])>3 and min(B,fx,fy)>0,
        "invalid_scene")
    uv=project_jacobian(q,*world,eye)[0]
    lo=np.maximum(0,np.floor(uv.min(0)-6).astype(int))
    hi=np.minimum(shape[::-1],np.ceil(uv.max(0)+7).astype(int))
    require(hi[0]>lo[0] and hi[1]>lo[1],"offscreen")
    y,x=np.mgrid[lo[1]:hi[1],lo[0]:hi[0]]
    centers=np.stack(((x-cx+eye*dcx)/fx,(y-cy)/fy,np.ones_like(x)),axis=2)
    # Slab intersection returns only true entering faces, not extrapolated
    # planes from a face on the other side of an occlusion boundary.
    axes=np.column_stack((basis@rot(q[2]),n))
    origin=np.r_[eye*B,0.,0.]
    height=b+origin@n
    require(height>q[5],"eye_below_roof")
    center=basis@q[:2]+n*(q[5]/2.-b)
    eye_frame=(origin-center)@axes
    half=q[3:]*.5
    v=centers@axes
    safe=np.where(abs(v)>1e-12,v,np.where(v<0.,-1e-12,1e-12))
    d0=(-half-eye_frame)/safe
    d1=(half-eye_frame)/safe
    first=np.minimum(d0,d1)
    near=first.max(2)
    hit=(near>0)&(near<=np.maximum(d0,d1).min(2))
    require(hit.sum()>=36,"unresolved_projection")
    base=-fx*B*(centers@n)/height
    diff=fx*B/np.where(hit,near,1.)-base
    require(np.min(diff[hit])>-.00001 and np.min(base[hit])>0.,"desk_behind_camera")
    # Extend the silhouette's *motion* into the optical blur footprint.
    # These exterior rays never count as measured depth or enter xyz.
    dist,idx=distance_transform_edt(~hit,return_indices=True)
    inner=cv2.distanceTransform(hit.astype("u1"),cv2.DIST_L2,5)
    return dict(x=x,y=y,on=hit,face=np.argmax(first,axis=2),flat=base,delta=diff[tuple(idx)],
                outside=dist,inside=inner)


def take(gridfield,blur,world,shape,dy):
    fx,fy,cx,cy,B,dcx=world[-1]
    g=gridfield
    edge=(g["outside"]<=1.8*blur)&(g["inside"]<2.6*blur)
    sites=(g["outside"]<=1.8*blur)&(g["delta"]>0.)
    xyz=[]
    for mask,limit in ((edge,4096),(~edge,2048)):
        iy,ix=np.nonzero(sites&mask)
        ids=np.linspace(0,len(iy)-1,min(len(iy),limit),dtype=int)
        xyz.extend(zip(iy[ids],ix[ids]))
    require(len(xyz)>45,"insufficient_footprint")
    at=tuple(np.asarray(xyz).T)
    u,v=g["x"][at],g["y"][at]
    d=g["flat"][at]+dcx
    delta=g["delta"][at]
    radius=.5*abs(d)+.75*abs(delta)
    valid=(u>radius+6)&(u<shape[1]-7-radius)&(v>7)&(v<shape[0]-8)
    require(valid.all() and abs(dy)<.5,"clipped")
    n=max(5,int(np.ceil(4.*blur)))
    block=(u//n)+(shape[1]//n+1)*(v//n)
    return u,v,d,delta,np.unique(block,return_inverse=True)[1]


def field(images,work,dy,uncert):
    # Equal subpixel phases in both cameras at every hypothesis. Samples
    # at x_l/r = u +/- (dcx + d_floor + strength * delta) / 2.
    u,v,d,delta,block=work
    h,w=images[0].shape
    require(len(images)==2 and images[1].shape==(h,w) and min(uncert)>0,"invalid_sensor")
    margin=.5*abs(d)+.75*abs(delta)
    x0,y0=max(0,int((u-margin).min())-10),max(0,int(v.min())-10)
    x1,y1=min(w,int((u+margin).max())+12),min(h,int(v.max())+12)
    r=np.stack([v-y0,u-x0])
    views=[]
    for img in images:
        tile=img[y0:y1,x0:x1].astype("f")
        blurred=cv2.GaussianBlur(tile,(7,7),.85)
        coef=spline_filter(blurred,order=3)
        views.append(coef)
    def sample(img,y,x):
        return map_coordinates(img,(y,x),order=3,prefilter=False)
    def rays(photo,k):
        y=r[0]-k*dy
        x=r[1]+k*photo
        p=views[int(k<0)]
        return sample(p,y,x), (sample(p,y,x+.25)-sample(p,y,x-.25))*2., (sample(p,y+.25,x)-sample(p,y-.25,x))*2.
    def at(strength,scale):
        photo=d+strength*delta
        L,lx,ly=rays(photo,.5)
        R,rx,ry=rays(photo,-.5)
        # Profile the unknown gain and black level, separately under
        # both hypotheses. Residual is L-R, not distance to the renderer.
        a=L-R
        intensity=.5*(L+R)
        b=np.column_stack((np.ones(len(a)),intensity-np.mean(intensity)))
        w=np.ones(len(a))
        coeff=np.zeros(2)
        for _ in range(6):
            xb=b.T*w
            coeff=np.linalg.solve(xb@b+np.diag([.01,128.]),xb@a)
            residual=a-b@coeff
            if scale is None:sig=max(1.,float(mad(residual)))
            else:sig=scale
            w=1./(1.+(residual/(2.5*sig))**2)
        require(abs(coeff[1])<.6 and abs(coeff[0])<80.,"gain_conflict")
        def derivative(x,y):return .5*((1.-.5*coeff[1])*x+(1.+.5*coeff[1])*y)
        fx=derivative(lx,rx)
        fy=-derivative(ly,ry)
        design=np.column_stack((fx*delta,fx,fy))
        bt=b.T*w
        design-=b@np.linalg.solve(bt@b+np.diag([.01,128.]),bt@design)
        v0=2.5*sig
        loss=.5*v0*v0*np.log1p((residual/v0)**2)
        g=w*residual*design[:,0]
        step=(w*design[:,0])@design
        require(step[0]>1.e-8,"no_x_evidence")
        return dict(sig=sig,score=g,info=step,loss=loss,fit=coeff,w=w*design[:,0]**2)
    first=at(1.,None)
    sigma=first["sig"]
    zero=at(0.,sigma)
    full=at(1.,sigma)
    pilot=.5 if np.percentile(delta,90)<.8 else 1.
    s=pilot
    final=at(s,sigma)
    # A bounded local search is not a global optical flow solution.
    # Always include the flat and full endpoints, including for large relief.
    def cost(t):return t["loss"].sum()
    s,final=min([(0.,zero),(1.,full),(s,final)],key=lambda pair:cost(pair[1]))
    for i in range(9):
        correction=np.clip(-final["score"].sum()/final["info"][0],-.35,.35)
        if abs(correction)<.001:break
        test=float(np.clip(s+correction,-.5,1.5))
        if abs(test-s)<1e-6:break
        trial=at(test,sigma)
        if cost(trial)>=cost(final):break
        s,final=test,trial
    info=final["info"]
    weights=np.bincount(block,weights=final["w"])
    effective=weights.sum()**2/(weights@weights)
    score=np.bincount(block,weights=final["score"])
    # Allow a common vertical residual and disparity offset measured on
    # the support. Block variance does not assume adjacent pixels independent.
    robust=float(np.linalg.norm(score)/info[0])
    nominal=sigma/np.sqrt(info[0])
    registered=np.linalg.norm(info[1:]*np.asarray(uncert))/info[0]
    se=float(np.hypot(max(nominal,robust),registered))
    gain=np.bincount(block,weights=zero["loss"]-full["loss"])
    gain_score=float(gain.sum()/max(1e-6,np.linalg.norm(gain)))
    finite=[se,s,gain_score,nominal,robust,registered,effective]
    require(np.isfinite(finite).all() and se>0.,"unmeasurable")
    verified=effective>=6. and s>3.*se and abs(1.-s)<3.*se and gain_score>3.
    return dict(n=len(block),blocks=float(effective),strength=float(s),se=se,
        formal=float(nominal),cluster=float(robust),desk=float(registered),sigma=float(sigma),
        log_gain=float(gain.sum()/(sigma**2)),block_gain=gain_score,relief=bool(verified))


def measured(q6,flags,g,dcx,sigma,sigma_d):
    # Independent *representation*, not independent sensor draws. Both checks
    # use the same pair. Only trusted FPGA observations participate.
    y,x=g["y"],g["x"]
    z=q6[y,x]
    n=flags[y,x]
    inner=(g["inside"]>min(3.,.32*g["inside"].max()))&g["on"]
    ok=reliable(z,n)&inner
    delta=g["delta"][ok]
    diff=z[ok]/64.-dcx-g["flat"][ok]
    require(sigma>0. and len(delta)>=32 and np.max(delta)>0,"few_measurements")
    groups=np.unique((y[ok]//7)*(q6.shape[1]//7+1)+x[ok]//7,return_inverse=True)[1]
    expected=delta@delta
    gain=np.minimum(abs(diff),abs(delta)+sigma)-np.minimum(abs(diff-delta),abs(delta)+sigma)
    # Student residual with local linear estimate about the predicted relief.
    scale=max(sigma,1./64.)
    s=1.
    for i in range(9):
        err=diff-s*delta
        weight=1./(1.+(err/(2.5*scale))**2)
        v=weight*delta
        s=(v@diff)/(v@delta)
    S=np.bincount(groups,weights=v*(diff-s*delta))
    blocks=np.bincount(groups,weights=v*delta)
    ng=blocks.sum()**2/(blocks@blocks)
    st=np.hypot(max(scale*np.linalg.norm(v),np.linalg.norm(S)),sigma_d*v.sum())/(v@delta)
    win=np.bincount(groups,weights=gain)
    score=float(win.sum()/max(1.e-6,np.linalg.norm(win)))
    agree=abs(diff-delta)<=3.*scale
    support=float(agree.mean())
    good=ng>=5. and s>3.*st and abs(s-1.)<3.*st and support>.60 and score>2.5
    require(np.isfinite([expected,st,s,ng,support,score]).all() and st>0.,"bad_surface")
    return dict(n=len(diff),possible=int(inner.sum()),coverage=float(ok.sum()/inner.sum()),
        blocks=float(ng),consistent=int(agree.sum()),support=support,median_gap=float(np.median(delta)),
        strength=float(s),se=float(st),block_gain=score,relief=bool(good))



