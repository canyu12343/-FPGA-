"""Passive textured-face observations tied to one candidate box.

Rays are constrained by original Q6 and the connected face of an upright
cuboid. At most one optical normal equation per face is accumulated.
Uniform regions and visibility switches carry no texture information.
Only the box is optimized. There is no writable disparity map.
"""
from workstation_depth_v9 import np,cv2
from silhouette_v71 import rot
from edge_bundle_v9 import geometry
from desk_registration_v9 import transport
from stereo_support_v9 import localize
from distributed_desk_v9 import take
from visible_faces_v9 import panels
from plane_model_v7 import mad
from udp_contest_v9 import reliable
from metrology_v9 import support_after_update
from contest_precision_v9 import budget,FACTOR
from panel_policy_v9 import pose,common_region
import outline_statistics_v9 as outlines
from scipy.optimize import minimize
from rigid_kernels_v9 import project_jacobian
FAIL=(ValueError,np.linalg.LinAlgError,cv2.error,FloatingPointError)


def plane(q,scene,axis):
    """Affine rectified disparity p dot normalized camera ray. J is dp/dq."""
    n,b,A,c=scene
    fb=c[0]*c[4]
    J=np.zeros((3,6))
    if axis==2:
        gap=b-q[5]
        if gap<=2.:raise ValueError("roof_too_high")
        p=-n*fb/gap
        J[:,5]=p/gap
        return p,J
    if axis not in (0,1):raise ValueError("unknown_axis")
    R=rot(q[2])
    v=R[:,axis]
    v1=R[:,1-axis]*(1.-2*axis)
    unit=A@v
    x=q[:2]@v
    sign=np.sign(x)
    offset=x-sign*q[3+axis]*.5
    if min(sign*offset,sign*(offset-c[4]*unit[0]))<=2.:raise ValueError("one_eye_only")
    p=unit*(fb/offset)
    J[:,:2]=-np.outer(p,v)/offset
    J[:,2]=(A@v1*fb-p*(q[:2]@v1))/offset
    J[:,3+axis]=p*(.5*sign/offset)
    return p,J


def select(images,q6,c,scene,seed,noise,shift):
    """Only sample a visible interior in both eyes, including right FoV checks."""
    left,faces=panels(seed,*scene,0)
    right,others=panels(seed,*scene,1)
    right+=np.array([0.,shift])
    n,b,A,cam=scene
    fx,fy,cx,cy,B,dc=cam
    h,w=q6.shape
    for face in faces:
        if not any(set(face)==set(o) for o in others):continue
        axis=2 if np.all(face%2==1) else (0 if np.all((face&4)==(face[0]&4)) else 1)
        try:p,_=plane(seed,scene,axis)
        except ValueError:continue
        def interior(uv):
            x,y,width,height=cv2.boundingRect(uv[face].astype("f"))
            if min(x,y,w-x-width,h-y-height)<3:return
            patch=np.zeros((height+4,width+4),"u1")
            origin=np.array([x-2,y-2])
            cv2.fillConvexPoly(patch,np.rint((uv[face]-origin)*16).astype("i"),1,shift=4)
            dist=cv2.distanceTransform(patch,cv2.DIST_L2,5)
            return origin,dist
        a,r=interior(left),interior(right)
        if a is None or r is None:continue
        origin,mask=a
        y,x=np.nonzero(mask>3.8)
        if len(x)<70:continue
        x+=origin[0];y+=origin[1]
        rays=np.column_stack(((x-cx)/fx,(y-cy)/fy,np.ones(len(x))))
        ref=rays@p
        k=np.rint(ref+dc).astype(int)
        yy=np.rint(y+shift).astype(int)-r[0][1]
        xx=x-k-r[0][0]
        observe=q6[y,x].astype(float)/64.-dc
        ok=(yy>=0)&(xx>=0)&(xx<r[1].shape[1])&(yy<r[1].shape[0])&(x>6)&(x-k>6)&(x-k<w-7)&(x<w-7)
        ok[ok]&=r[1][yy[ok],xx[ok]]>3.
        ok&=reliable(q6[y,x],c[y,x])&(ref>0)&(abs(observe-ref)<max(.45,5.*noise))
        used=np.flatnonzero(ok)
        if len(used)<60:continue
        if len(used)>3600:used=used[np.linspace(0,len(used)-1,3600,dtype=int)]
        yield axis,p,y[used],x[used],k[used],rays[used],observe[used]


def register(images,scene,shift,noise,part):
    """Small subpixel registration about a plane already seen by the FPGA.

    The common shift tests the plane offset. Other parameters enter through
    the gradient-weighted mean ray, so the solver can move an oblique side
    without fixing its yaw. Broad patches give a stronger height constraint.
    """
    fx,fy,cx,cy,B,dc=scene[-1]
    axis,p,y,x,k,rays,observed=part
    w=images[0].shape[1]
    addr=tuple((y*w+u)[:,None]+np.arange(-6,7) for u in (x,x-k))
    den=2.-p[0]/fx
    if not 1.2<den<2.8:raise ValueError("grazing_plane")
    delta=0.
    for it in range(16):
        t=(rays@p+dc-k+delta-.5*shift*p[1]/fy)/den
        l,g,_=take(images[0],addr[0],t,-.5*shift)
        r,h1,_=take(images[1],addr[1],-t,.5*shift)
        if min(l.std(),r.std())<4.:raise ValueError("untextured")
        gain=float(np.clip(l.std()/r.std(),.65,1.55))
        error=l-gain*r
        error-=np.median(error)
        s=max(1.,float(mad(error)))
        wt=1./(1.+(error/(2.75*s))**2)
        J=np.column_stack(((g+gain*h1)/den,np.ones(len(l)),r-r.mean()))
        gram=J.T@(wt[:,None]*J)
        if np.linalg.cond(gram)>1.e6:raise ValueError("unstable_offset")
        W=np.linalg.solve(gram,J.T*wt)
        step=-W@error
        if not np.isfinite(step).all() or abs(delta+step[0])>.6:raise ValueError("face_step")
        if abs(step[0])<.0002:break
        delta+=step[0]
    else:raise ValueError("unsettled_face")
    rho=float(np.corrcoef(l,r)[0,1])
    if not np.isfinite(rho) or rho<.80:raise ValueError("unmatched_texture")
    # Both read noise and neighboring correlation enter the uncertainty.
    cluster=x//6+(w//6+1)*(y//6)
    err=error+J@step
    influence=np.bincount(cluster,weights=W[0]*err)
    power=np.bincount(cluster,weights=W[0]**2)
    count=float(power.sum()**2/max(1.e-20,power@power))
    if count<4:raise ValueError("localized_texture")
    std=float(np.sqrt(influence@influence+s**2*(W[0]@W[0])))
    if not np.isfinite(std) or std<=0:raise ValueError("uncertain_flow")
    rays=rays.copy()
    rays[:,0]+=t/fx
    rays[:,1]-=.5*shift/fy
    center=(W[0]*J[:,0])@rays
    compare=abs(observed-(part[5]@p+delta))
    support=float(np.mean(compare<=max(.08,3.*noise)))
    if support<.62:raise ValueError("inconsistent_q6")
    target=float(center@p+delta)
    desk=-fx*B*(center@scene[0])/scene[1]
    if target<=0 or target<=desk:raise ValueError("not_elevated")
    return dict(axis=axis,ray=center.tolist(),disparity=target,desk=float(desk),measured=len(x),
                delta=float(delta),sigma_px=std,rho=rho,blocks=count,q6_fraction=support,iterations=it+1)


def observations(images,q6,c,scene,seed,noise,desk):
    work=[cv2.GaussianBlur(im.astype("f"),(7,7),.82) for im in images]
    result=[]
    failed={}
    for part in select(images,q6,c,scene,seed,noise,desk["shift_y_px"]):
        try:
            data=register(work,scene,desk["shift_y_px"],noise,part)
            # The desk defines the support. Include its separate scale
            # uncertainty in the face offset even though the plane is fixed.
            data["uncertainty"]=float(np.hypot(data["sigma_px"],desk["sigma_px"]))
            result.append(data)
        except FAIL as ex:failed[str(part[0])]=str(ex)
    return result,failed



def constraint(q,scene,observation):
    p,J=plane(q,scene,observation["axis"])
    r=np.asarray(observation["ray"])
    sd=observation["uncertainty"]
    return float((p@r-observation["disparity"])/sd),np.r_[(r@J)/sd,0.]


def edge_params(images,seed,scene,dy):
    terms=[]
    for e,im in enumerate(images):
        uv=project_jacobian(seed,*scene,e)[0]
        offset=[0.,e*dy]
        par=outlines.prepare(im,uv+offset)
        par["numeric"]="analytic"
        par["points"]=par["points"].astype(float)-offset
        terms.append(par)
    if terms[0]["gap"]*terms[1]["gap"]<0:raise ValueError("inconsistent_edges")
    return terms


def optimize(images,seed,scene,desk,faces,mode="consensus"):
    """Common normals, displacement and blur across both eyes.

    Use full-shape Jacobians. The objective is in the unmodified camera
    samples, except for the separate plane registration.
    """
    n,b,A,cam=scene
    params=edge_params(images,seed,scene,desk["shift_y_px"])
    mm=np.linalg.norm(np.r_[seed[:2],b-seed[5]*.5])/cam[0]
    scales=np.array([mm,mm,mm/max(seed[3:]),mm,mm,mm,.22])
    extent=np.array([4.,4.,3.,8.,8.,8.,4.])
    origin=np.r_[seed,.85]
    lo=np.maximum(-extent,(np.r_[-np.inf,-np.inf,-np.inf,3.,3.,3.,.43]-origin)/scales)
    hi=np.minimum(extent,(np.r_[[np.inf]*5,b-3.,1.62]-origin)/scales)
    reg=1./np.array([4.,4.,3.,6.,6.,6.,1.])**2
    if mode not in ("robust","consensus","reweighted"):raise ValueError("unknown_penalty")
    def obj(x,logs=False,quadratic=False):
        y=origin+scales*x
        p=y[:6]
        eyes=[outlines.one_eye(t,p,*scene,e,y[6]) for e,t in enumerate(params)]
        ln=np.array([a[0] for a in eyes])/3.
        if logs:return ln
        cost=ln.sum()+.5*x@(x*reg)
        slope=(eyes[0][1]+eyes[1][1])/3.
        for m in faces:
            error,j=constraint(p,scene,m)
            if quadratic:
                # The optical constraints have already passed local texture,
                # dispersion and measured-Q6 checks. Enforce all faces. Reject
                # a disagreement after fitting instead of silencing that side.
                cost+=.5*error*error
                slope+=error*j
            else:
                cost+=2.5*np.log1p(error**2/4.)
                slope+=5.*error/(4.+error**2)*j
        return cost,slope*scales+x*reg
    x=np.zeros(7)
    def solve(origin,quadratic):
        solution=minimize(lambda xx:obj(xx,quadratic=quadratic),origin,jac=True,
                          bounds=list(zip(lo,hi)),method="L-BFGS-B",
                          options=dict(maxiter=70,ftol=1.e-11,maxcor=12))
        if not solution.success:raise ValueError("no_rigid_convergence")
        return solution
    result=solve(x,mode!="robust")
    if mode=="reweighted":result=solve(result.x,False)
    q=np.array(origin+result.x*scales)
    blur=float(q[-1])
    q=q[:6]
    if (not np.isfinite(q).all() or min(q[3:])<=3. or
        np.any(abs(result.x[:6])>.995*extent[:6]) or not .45<blur<1.60):raise ValueError("optimum_at_bound")
    info=np.zeros((7,7))
    var=info.copy()
    for e,p in enumerate(params):
        uv=project_jacobian(q,*scene,e)[0]+np.array([0.,e*desk["shift_y_px"]])
        if np.any(uv<3.) or np.any(uv>np.array(images[e].shape[::-1])-4):raise ValueError("outside_image")
        if set(cv2.convexHull(uv.astype("f"),returnPoints=False).ravel())!=set(p["hull"]):
            raise ValueError("visibility_switch")
        a,s=outlines.one_eye(p,q,*scene,e,blur,True)
        info+=a/3.
        var+=s/9.
    info[6,6]+=1./.22**2
    var[6,6]+=1./.22**2
    z=[]
    for ob in faces:
        err,j=constraint(q,scene,ob)
        z.append(err)
        wt=1. if mode=="consensus" else min(1.,5./(4.+err*err))
        info+=wt*np.outer(j,j)
        var+=max(wt,(wt*err)**2)*np.outer(j,j)
    inv=np.linalg.inv(info)
    robust=inv@var@inv
    J=np.zeros((4,7))
    for i,k in enumerate([3,4,5] if q[3]>=q[4] else [4,3,5]):J[i,k]=1./q[k]
    J[3]=J[:3].sum(0)
    std=np.maximum(np.diag(J@inv@J.T),np.diag(J@robust@J.T))
    if np.min(std)<=0 or not np.isfinite(std).all():raise ValueError("bad_curvature")
    gains=obj(x,True)-obj(result.x,True)
    return q,dict(penalty=mode,blur=blur,sigma_pct=(100*np.sqrt(std)).tolist(),gains=gains.tolist(),
                  changes=result.x.tolist(),steps=int(result.nit),residuals=z)


def initialize(images,q6,c,cam,loc,m):
    scene,desk,noise=localize(images,q6,c,cam,loc)
    if abs(desk["shift_y_px"])>.5:raise ValueError("misregistered")
    if m.get("valid"):
        q,prior=geometry(m,cam)
        start=transport(q,prior,scene)
        method="transfer"
    else:
        from tangent_cuboid_v9 import contours,dimensions
        edges=contours(images,q6,c,scene,noise)
        start,_=dimensions(edges,scene,desk["shift_y_px"])
        method="contours"
    for e in (0,1):
        uv=project_jacobian(start,*scene,e)[0]
        if np.any(uv<3.) or np.any(uv>np.array(q6.shape[::-1])-4):raise ValueError("cropped")
    return scene,desk,noise,start,method


def estimate(images,q6,c,cam,loc,initial,mode="consensus"):
    """Run as a development diagnostic, including rejects with explicit reasons."""
    from face_witness_v9 import oriented_roof
    out=dict(supported=False)
    try:
        scene,a,s,seed,method=initialize(images,q6,c,cam,loc,initial)
        out.update(method=method,desk=a,noise=s,seed=seed.tolist(),normal=scene[0].tolist(),
                   distance_mm=float(scene[1]))
        obs,bad=observations(images,q6,c,scene,seed,s,a)
        out.update(faces=obs,ignored=bad)
        if not obs:raise ValueError("no_textured_surface")
        fit,info=optimize(images,seed,scene,a,obs,mode)
        out.update(q=fit.tolist(),fit=info)
        dims,model=pose(out,cam)
        out["overlap"]=common_region(loc,model,q6.shape)
        v=support_after_update(fit,*scene,q6,6,c,s)
        out["observed"]=v
        if v["support"]<.62 or v["coverage"]<.5:raise ValueError("insufficient_q6")
        roof=oriented_roof(q6,c,fit,scene,s)
        out["roof"]=roof
        if not any(x["axis"]==2 and x["disparity"]-x["desk"]>5.*x["uncertainty"] for x in obs):
            raise ValueError("unverified_top")
        if max(map(abs,info["residuals"]))>3:raise ValueError("disagreeing_faces")
        if min(info["gains"])<=0:raise ValueError("one_eye_gain")
        z=roof["median_mm"]
        scale=100*a["sigma_px"]*z/(cam["fx"]*cam["baseline_mm"])
        angle=100.*np.radians(a["sigma_angle_deg"])
        L,W,H=dims
        slope=angle*np.r_[H/L,H/W,np.hypot(L,W)/H,np.hypot(L,W)/H]
        stress=FACTOR*np.sqrt(np.asarray(info["sigma_pct"])**2+np.array([1.,1.,1.,9.])*scale**2+slope**2)
        out["stress_pct"]=stress.tolist()
        if not np.isfinite(stress).all() or max(stress)>=budget(z):raise ValueError("joint_condition")
        out["supported"]=True
    except FAIL as e:out["reject"]=str(e) or type(e).__name__
    return out

