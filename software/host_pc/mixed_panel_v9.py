"""Experimental fixed-camera photometric pose for thin or distant boxes.

Fit one upright cuboid with a shared PSF and separate, unknown grayscale
levels for each visible face in each eye. The data term is a mixture of
projected *areas*, never a new depth map. Use only for TRAIN diagnostics.
"""
from workstation_depth_v9 import cv2,np
from visible_faces_v9 import panels
from panel_pose_v9 import integral
from rigid_kernels_v9 import project_jacobian
from plane_model_v7 import mad
from raw_surface_v9 import require

NAME="facet_mixture_diagnostic_1"
ERRORS=(FloatingPointError,np.linalg.LinAlgError,ValueError,cv2.error)


def design(im,q,scene,eye,dy):
    """Include narrow panels without requiring any uncontaminated pixel on them."""
    uv,faces=panels(q,*scene,eye)
    uv+=np.array([0.,eye*dy])
    require(np.all(uv>=4.) and np.all(uv<np.array(im.shape[::-1])-4.),"clipped_target")
    x0,y0=np.maximum(0,np.floor(uv.min(0)-25.).astype(int))
    x1,y1=np.minimum(im.shape[::-1],np.ceil(uv.max(0)+26.).astype(int))
    tile=im[y0:y1,x0:x1]
    origin=np.r_[x0,y0]
    def mask(poly):
        hull=cv2.convexHull(np.rint((poly-origin)*16).astype("i4"))
        use=np.zeros(tile.shape,"u1")
        cv2.fillConvexPoly(use,hull,1,shift=4)
        return use
    distance=lambda z:cv2.distanceTransform(z,cv2.DIST_L2,5)
    marker=mask(uv)
    outer=distance(1-marker)
    inside=distance(marker)
    bg=tile[(outer>6)&(outer<23)].astype(float)
    body=tile[inside>min(3.,.45*inside.max())].astype(float)
    require(len(bg)>=128 and len(body)>=12,"unresolved_body")
    center=float(np.median(body))
    base=float(np.median(bg))
    sd=max(2.,min(40.,float(mad(bg))))
    require(abs(center-base)>max(8.,sd),"no_foreground_contrast")
    boundary=(outer<5.5)&(inside<5.5)
    face_noise=[]
    for poly in faces:
        deep=distance(mask(uv[poly]))
        boundary|=(deep>0)&(deep<4.5)
        interior=tile[deep>=3.5].astype(float)
        if len(interior)>=20:face_noise.append(float(mad(interior)))
    # A few interior samples participate in estimating the unobserved radiance.
    y,x=np.nonzero(boundary)
    require(len(x)>=48,"short_hull")
    choice=np.linspace(0,len(x)-1,min(len(x),1500),dtype=int)
    iy,ix=np.nonzero((inside>=4.)&~boundary)
    mid=np.linspace(0,len(ix)-1,min(len(ix),300),dtype=int)
    x=np.r_[x[choice],ix[mid]]
    y=np.r_[y[choice],iy[mid]]
    scale=max(2.,min(25.,min(face_noise,default=float(mad(body)))))
    coords=np.column_stack((x,y))+origin
    blocks,block=np.unique((y//5)*tile.shape[1]+x//5,return_inverse=True)
    return dict(pts=coords-[0.,dy*eye],values=im[coords[:,1],coords[:,0]].astype(float)-base,
                base=base,body=center,photosigma=scale,background=sd,faces=faces,
                relative=(coords-uv.mean(0))/np.maximum(np.ptp(uv,0),1.),blocks=block,
                block_count=len(blocks))


def assemble(obs,v,world,eye):
    pose=v[:6]
    spread=v[6]
    uv,J=project_jacobian(pose,*world,eye)
    shares=[]
    gradients=[]
    for p in obs["faces"]:
        a,g=integral(obs["pts"],uv[p],J[p],spread)
        shares.append(a)
        gradients.append(g)
    A=np.stack(shares,1)
    occupancy=A.sum(axis=1)
    require(occupancy.max()<=1.00001 and A.min()>-1.e-5,"panel_order")
    # A weak common planar illumination drift is also estimated in each eye.
    X=np.column_stack((A,occupancy[:,None]*obs["relative"]))
    return X,np.stack(gradients,axis=1),occupancy


def evaluate(obs,v,world,e):
    X,ds,body=assemble(obs,v,world,e)
    y=obs["values"]
    var=1.5**2+(obs["photosigma"]*body)**2+(obs["background"]*(1.-body))**2
    m=len(obs["faces"])
    mean=np.r_[np.full(m,obs["body"]-obs["base"]),0.,0.]
    prior=np.diag(np.r_[np.full(m,1./64**2),np.full(2,1./12**2)])
    weight=1./var
    nu=5.
    # Profile the linear brightnesses inside every evaluation. Priors are
    # on exposed intensity and shading only, never on a size or pose.
    beta=mean.copy()
    for _ in range(12):
        xt=X.T*weight
        update=np.linalg.solve(xt@X+prior,xt@y+prior@mean)
        diff=np.max(abs(update-beta))
        beta=update
        r=y-X@beta
        weight=(nu+1.)/(nu*var+r*r)
        if diff<.003:break
    require(np.isfinite(beta).all(),"nonfinite_shade")
    obs_color=beta[:m]+obs["base"]
    shade=beta[:m][None,:]+(obs["relative"]@beta[m:])[:,None]
    J=np.einsum("nm,nmk->nk",shade,ds)
    grad_var=(obs["photosigma"]**2*body-obs["background"]**2*(1.-body))[:,None]*ds.sum(1)
    # Eliminate radiance directions before estimating pose sensitivity.
    wx=X.T*weight
    inv=np.linalg.inv(wx@X+prior)
    link=inv@(wx@J)
    projected=J-X@link
    info=(projected.T*weight)@projected+link.T@prior@link+2.*(grad_var.T/var**2)@grad_var
    score=-((weight*r)[:,None]*J)+((1.-weight*r*r)/var)[:,None]*grad_var
    adjusted=score+((weight*r)[:,None]*(X@link))
    blocks=np.zeros((obs["block_count"],7))
    np.add.at(blocks,obs["blocks"],adjusted)
    loss=.5*((beta-mean)@prior@(beta-mean)+np.sum(np.log(var)+(nu+1.)*np.log1p(r*r/(nu*var))))
    gap=np.zeros(m)
    for i in range(1,m):
        gap[i]=abs(beta[i]-beta[0])/max(.01,np.sqrt(inv[0,0]+inv[i,i]-2*inv[0,i]))
    return dict(value=float(loss),grad=score.sum(0),info=info,cluster=blocks.T@blocks,
                radiance=obs_color.tolist(),visible=X[:,:m].sum(0).tolist(),
                seam=gap.tolist(),iterations=_+1)

def sensitivity(terms,q):
    # Do not include initialization priors in the geometric error estimate.
    info=sum(x["info"] for x in terms)
    cov=np.linalg.inv(info)
    robust=cov@sum(x["cluster"] for x in terms)@cov
    d=np.zeros((4,7))
    for j,i in enumerate([3,4,5] if q[3]>=q[4] else [4,3,5]):d[j,i]=1./q[i]
    d[-1]=d[:3].sum(0)
    var=np.maximum(np.diag(d@cov@d.T),np.diag(d@robust@d.T))
    require(np.isfinite(var).all() and min(var)>0,"no_information")
    return (np.sqrt(var)*100.).tolist()


def fit(images,start,scene,dy):
    n,b,basis,cam=scene
    require(abs(dy)<.5 and len(images)==2 and np.isfinite(start).all(),"unstable_support")
    init=[design(im,start,scene,e,dy) for e,im in enumerate(images)]
    z=(basis@start[:2]+n*(start[5]*.5-b))[2]
    step=z/cam[0]
    norm=np.r_[step,step,step/max(start[3:]),step,step,step,.25]
    initial=np.r_[start,1.]
    penalty=np.diag([1./36.,1./36.,1./36.,1./64.,1./64.,1./64.,.10])
    def evaluate_at(x):
        v=initial+x*norm
        require(min(v[3:6])>3 and b-v[5]>3. and .42<v[6]<1.8,"unstable_proposal")
        both=[evaluate(obs,v,scene,e) for e,obs in enumerate(init)]
        g=norm*sum(y["grad"] for y in both)+penalty@x
        h=np.outer(norm,norm)*sum(y["info"] for y in both)+penalty
        loss=sum(y["value"] for y in both)+.5*x@penalty@x
        return loss,g,h,both
    x=np.zeros(7)
    loss,g,h,p=evaluate_at(x)
    costs=[j["value"] for j in p]
    damping=.005
    converged=False
    count=0
    for iteration in range(36):
        diag=np.maximum(np.diag(h),.1)
        delta=-np.linalg.solve(h+damping*np.diag(diag),g)
        length=np.linalg.norm(delta,np.inf)
        if length<.00025 and damping<=.1:
            converged=True
            break
        trial=x+delta/max(1.,length/1.7)
        try:
            value,grad,info,terms=evaluate_at(trial)
        except ERRORS:
            damping*=4.
            continue
        if value>=loss:
            damping*=4.
            continue
        count+=1
        if loss-value<1.e-5 and damping<.2:converged=True
        x,loss,g,h,p=trial,value,grad,info,terms
        damping=max(.00001,damping/3.)
        if converged:break
    final=initial+norm*x
    q=final[:6]
    require(np.isfinite(final).all() and count>0,"no_descent")
    for e,obs in enumerate(init):
        uv,faces=panels(q,*scene,e)
        uv[:,1]+=e*dy
        require(len(faces)==len(obs["faces"]) and all(np.array_equal(u,w) for u,w in zip(faces,obs["faces"])),
                "changed_visibility")
        require(np.all(uv>=3) and np.all(uv<np.array(images[e].shape[::-1])-3),"reaches_sensor_boundary")
    return q,dict(iterations=iteration+1,updates=count,converged=converged,blur=float(final[6]),
                gains=[float(u-v["value"]) for u,v in zip(costs,p)],step=x.tolist(),
                radiance=[v["radiance"] for v in p],seam=[v["seam"] for v in p],
                sensitivity=sensitivity(p,q),areas=[v["visible"] for v in p])


def trial(pair,q,c,cam,loc):
    """Light/geometry diagnostics only. No new path to the application."""
    from stereo_support_v9 import localize
    from tangent_cuboid_v9 import contours,dimensions
    from contest_precision_v9 import check_scale
    from optical_meter_v9 import binocular
    from panel_policy_v9 import pose,common_region,edge_margin
    from face_witness_v9 import oriented_roof
    from metrology_v9 import support_after_update
    from surface_compete_v9 import valid_proof
    from udp_contest_v9 import reliable
    result=dict(method=NAME,proven=False)
    try:
        require(loc.get("found") and valid_proof(loc),"unlocated")
        q=np.where(reliable(q,c),q,65535).astype("<u2")
        world,desk,noise=localize(pair,q,c,cam,loc)
        dy=desk["shift_y_px"]
        require(desk["support"]>=.7 and abs(dy)<.5,"unstable_desk")
        edges=contours(pair,q,c,world,noise)
        a,init=dimensions(edges,world,dy)
        result["start"]=a.tolist()
        best,report=fit(pair,a,world,dy)
        result.update(q=best.tolist(),normal=world[0].tolist(),distance_mm=float(world[1]),fit=report)
        require(report["converged"],"no_convergence")
        require(.46<report["blur"]<1.6 and min(report["gains"])>0.,"weak_optimization")
        require(all(min(x)>=0 and max(x)<=255 for x in report["radiance"]),"impossible_shade")
        require(all(max(x)>=3 for x in report["seam"]),"weak_internal_edge")
        model=pose(result,cam)[1]
        result["overlap"]=common_region(loc,model,q.shape)
        result["observed"]=s=support_after_update(best,*world,q,6,c,noise)
        require(s["coverage"]>=.5 and s["support"]>.60,"raw_depth")
        result["roof"]=roof=oriented_roof(q,c,best,world,noise)
        pairproof,_,strong=binocular(pair,best,world,dy,report["blur"])
        require(strong>=3.,"edge_rejected")
        edge_margin(pairproof)
        z=roof["median_mm"]
        scale=100.*desk["sigma_px"]*z/(cam["fx"]*cam["baseline_mm"])
        result["stress"]=quality=check_scale(z,np.hypot(report["sensitivity"],np.array([1.,1.,1.,3.])*scale).tolist())
        require(quality["within"],"conditional_precision")
        result["proven"]=True
    except ERRORS as e:result.update(reject=str(e) or type(e).__name__)
    return result

