"""Unreferenced stereo silhouette fitting from observed texture statistics.

We integrate the radiance on both sides of an edge as nuisance variables.
The only inputs are current grayscale images, camera geometry and a cuboid
seed from observed Q6 surfaces. No class model or calibration lookup table.
Blockwise covariance is measured in the same image, never across scenes.
"""
import numpy as np
import cv2
from scipy.optimize import minimize
from contour_psf_v9 import pixel_terms,vertex_grad,separations
from silhouette_v71 import project

SPAN=9


def _texture(im,mask,axis,size=SPAN):
    """Observed orientation-specific covariance. Shrink toward a diagonal
    when there are few complete patches (e.g. a projected narrow panel)."""
    valid=im[mask].astype(float)
    if valid.size<25:raise ValueError("texture_too_few_interior_samples")
    low,high=np.percentile(valid,[2,98])
    mu=valid.clip(low,high).mean()
    v=max(2.25,float(np.mean((valid.clip(low,high)-mu)**2)))
    view=np.lib.stride_tricks.sliding_window_view
    roi=view(im,size,axis=axis)
    pure=view(mask,size,axis=axis).all(axis=-1)
    a=roi[pure]
    if len(a)<size*2:
        # Use autocorrelation of the available lags. Cosine taper bounds
        # correlations when the projected interior does not span a full strip.
        cov=np.eye(size)*v
        ii=np.arange(size)
        for lag in range(1,size):
            sl=(slice(None),slice(None,-lag))[:: (1 if axis==1 else -1)]
            sr=(slice(None),slice(lag,None))[:: (1 if axis==1 else -1)]
            ok=mask[sl]&mask[sr]
            if ok.sum()<20:break
            c=np.mean((im[sl][ok].astype(float)-mu)*(im[sr][ok].astype(float)-mu))
            cov[abs(ii[:,None]-ii)==lag]=np.clip(c,-v,v)*(.5+.5*np.cos(lag*np.pi/size))
        w,basis=np.linalg.eigh(cov)
        cov=(basis*np.maximum(w,.04*v))@basis.T
    else:
        a=a[::max(1,len(a)//4000)].astype(float)
        a=a.clip(low,high)-mu
        cov=a.T@a/len(a)
        cov=(cov+cov[::-1,::-1])*.5
        ratio=min(.25,size/len(a))+.012
        cov=(1-ratio)*cov+ratio*v*np.eye(size)
    return mu,cov


def _strips(uv,hull,shape):
    h,w=shape
    offsets=np.arange(SPAN)-SPAN//2
    patches=[]
    for edge,(i,j) in enumerate(zip(hull,np.roll(hull,-1))):
        mid=uv[i]
        u=uv[j]-mid
        major=int(abs(u[1])>abs(u[0]))
        if abs(u[major])<1.:continue
        start,end=sorted([mid[major],mid[major]+u[major]])
        k=np.arange(np.ceil(start),np.ceil(end))
        jump=max(1,int(np.ceil(len(k)/110)))
        k=k[jump//2::jump]
        p=mid+((k-mid[major])/u[major])[:,None]*u
        xy=np.repeat(np.rint(p).astype("i")[:,None,:],SPAN,axis=1)
        xy[:,:,1-major]+=offsets
        ok=((xy>=0)&(xy<[w,h])).all(axis=(1,2))
        if ok.any():patches.append((xy[ok],major,edge))
    if not patches:raise ValueError("no_visible_strips")
    return patches


def prepare(img,uv):
    """Extract integer samples, avoiding resampling artefacts on an edge."""
    h,w=img.shape
    hull=cv2.convexHull(uv.astype("f"),returnPoints=False).ravel()
    if len(hull)<4:raise ValueError("occlusion")
    x0,y0=np.maximum(0,np.floor(uv.min(axis=0)-28).astype(int))
    x1,y1=np.minimum([w,h],np.ceil(uv.max(axis=0)+29).astype(int))
    if min(y1-y0,x1-x0)<24:raise ValueError("visible_patch_too_small")
    mask=np.zeros((y1-y0,x1-x0),np.uint8)
    cv2.fillConvexPoly(mask,np.rint((uv[hull]-[x0,y0])*16).astype("i"),1,shift=4)
    inside=cv2.distanceTransform(mask,cv2.DIST_L2,5)
    outside=cv2.distanceTransform(1-mask,cv2.DIST_L2,5)
    im=img[y0:y1,x0:x1]
    fg=inside>min(4.,.45*inside.max())
    bg=(outside>6)&(outside<26)
    if fg.sum()<24 or bg.sum()<150:raise ValueError("too_little_exposed_desk")
    f=[_texture(im,fg,axis) for axis in (0,1)]
    b=[_texture(im,bg,axis) for axis in (0,1)]
    gap=f[0][0]-b[0][0]
    if abs(gap)<9:raise ValueError("unreliable_contrast")
    strips=_strips(uv,hull,img.shape)
    coords=np.concatenate([p for p,axis,edge in strips])
    kind=np.concatenate([np.full(len(p),axis,dtype=int) for p,axis,edge in strips])
    blocks=np.concatenate([edge*1024+np.arange(len(p))//6 for p,axis,edge in strips])
    blocks=np.unique(blocks,return_inverse=True)[1]
    if len(coords)<20:raise ValueError("insufficient_strips")
    y,x=coords[:,:,1],coords[:,:,0]
    ids,back=np.unique((y*w+x).ravel(),return_inverse=True)
    points=np.stack((ids%w,ids//w),axis=1)
    sample=img[y,x].astype(float)
    # axis=0 for a vertical scan (constant x), axis=1 for a horizontal scan.
    c0=np.stack([s[1] for s in b])[kind]
    c1=np.stack([s[1] for s in f])[kind]
    noise=np.eye(SPAN)*2.25
    return dict(points=points,hull=hull,idx=back.reshape(y.shape),gap=gap,offset=sample-b[0][0],
                foreground=c1,background=c0,noise=noise,blocks=blocks)


def likelihood(obs,alpha,with_info=False):
    """Marginal multivariate Student-t likelihood for each 1-D patch."""
    a=alpha[obs["idx"]]
    r=obs["offset"]-obs["gap"]*a
    low=obs["background"]*(1.-a[:,None,:])
    high=obs["foreground"]*a[:,None,:]
    diagonal=high-low
    cov=low+diagonal*a[:,:,None]+obs["noise"]
    inv=np.linalg.inv(cov)
    u=(inv@r[:,:,None])[:,:,0]
    power=np.sum(u*r,axis=1)
    df=6.
    lam=(df+r.shape[1])/(df+power)
    signs,logdet=np.linalg.slogdet(cov)
    if np.min(signs)<=0:raise ValueError("nonpositive_covariance")
    cost=.5*(logdet+(df+r.shape[1])*np.log1p(power/df))
    # dC/da_i = e_i d_i^T + d_i e_i^T, d_i = diagonal[i].
    g=np.sum(diagonal*inv,axis=2) - lam[:,None]*u*(obs["gap"]+(diagonal@u[:,:,None])[:,:,0])
    if with_info:
        m=diagonal@inv
        fisher=obs["gap"]**2*inv+m*m.transpose(0,2,1)+inv*(m@diagonal.transpose(0,2,1))
        return cost,g,fisher*np.minimum(1.,lam[:,None,None])
    return cost,np.bincount(obs["idx"].ravel(),weights=g.ravel(),minlength=len(alpha))


def one_eye(params,q,n,b,basis,cam,eye,sigma,with_info=False):
    vertices,edges=vertex_grad,pixel_terms
    if params.get("numeric","reference")!="reference":
        from rigid_kernels_v9 import edge_integrals as edges
        if params["numeric"]=="analytic":
            from rigid_kernels_v9 import project_jacobian as vertices
    uv,j=vertices(q,n,b,basis,cam,eye)
    hull=params["hull"]
    a,g,t,normal,z=edges(params["points"],uv[hull],sigma)
    move=np.einsum("ij,ijk->ik",normal,j[hull])
    other=np.einsum("ij,ijk->ik",normal,np.roll(j[hull],-1,axis=0))
    jac=np.column_stack((-(g*(1.-t))@move-(g*t)@other,-np.sum(z*g,axis=1)))
    if with_info:
        cost,grad,curv=likelihood(params,a,True)
        ji=jac[params["idx"]]
        scores=np.einsum("ijk,ij->ik",ji,grad)
        info=np.einsum("ijk,ijl->kl",ji,curv@ji)
        blocks=params["blocks"]
        cl=np.zeros((int(blocks.max())+1,7))
        np.add.at(cl,blocks,scores)
        return info,cl.T@cl
    cost,grad=likelihood(params,a)
    return float(cost.sum()),grad@jac

def sensitivity(params,q,n,b,basis,cam,sigma,stereo_std=None):
    """Conditional sensitivity with scanner-block residual correlations.
    Not a confidence interval. Common calibration bias is not represented."""
    info=np.zeros((7,7))
    score=np.zeros_like(info)
    for eye,par in enumerate(params):
        f,s=one_eye(par,q,n,b,basis,cam,eye,sigma,True)
        info+=f
        score+=s
    corr=3.
    prior=np.zeros((7,7))
    prior[6,6]=1/.22**2
    if stereo_std is not None:prior[5,5]=1./max(.01,stereo_std)**2
    cinv=np.linalg.inv(info/corr+prior)
    robust=cinv@(score/(corr*corr)+prior)@cinv
    jac=np.zeros((4,7))
    for index,k in enumerate([3,4,5] if q[3]>=q[4] else [4,3,5]):jac[index,k]=1/q[k]
    jac[3]=jac[:3].sum(axis=0)
    scale=np.maximum(np.diag(jac@cinv@jac.T),np.diag(jac@robust@jac.T))
    if not np.isfinite(scale).all() or scale.min()<=0:raise ValueError("insufficient_information")
    return (100*np.sqrt(scale)).tolist()


def refine(images,q,n,b,basis,cam,locked_std=None,soft=None,keep_height=False,*,patch_model=None,numeric="reference"):
    """Fit one rigid silhouette and blur to both eyes. Optionally constrain
    height with an independent measured top/desk shift and its uncertainty."""
    if len(images)!=2 or images[0].shape!=images[1].shape:raise ValueError("pair")
    q=np.asarray(q,dtype=float)
    if q.shape!=(6,) or not np.isfinite(q).all() or min(q[3:])<=3 or q[5]>=b-3:raise ValueError("seed")
    base=[project(q,n,b,basis,cam,e) for e in range(2)]
    if any(np.any(u<3) or np.any(u>np.array(images[0].shape[::-1])-4) for u in base):
        raise ValueError("clipped_seed")
    params=[prepare(img,v) if patch_model is None else patch_model(img,v,e)
            for e,(img,v) in enumerate(zip(images,base))]
    if numeric!="reference":params=[dict(p,numeric=numeric) for p in params]
    if params[0]["gap"]*params[1]["gap"]<0:raise ValueError("different_polarities")
    mm_px=np.sqrt(q[0]**2+q[1]**2+(b-q[5]*.5)**2)/cam[0]
    scale=np.r_[mm_px,mm_px,mm_px/max(q[3:]),mm_px,mm_px,mm_px,.22]
    bounds=np.array([4.,4.,3.,8.,8.,8.,4.])
    lo=np.maximum(-bounds,(np.r_[-np.inf,-np.inf,-np.inf,3.,3.,3.,.42]-np.r_[q,.85])/scale)
    hi=bounds.copy()
    hi[5]=min(hi[5],(b-3.-q[5])/scale[5])
    if locked_std is not None or keep_height:lo[5]=hi[5]=0
    prior=np.r_[q,.85]
    def score(x,detail=False):
        value=prior+scale*x
        vals=[]
        grad=np.zeros(7)
        for eye in range(2):
            val,g=one_eye(params[eye],value[:6],n,b,basis,cam,eye,value[6])
            vals.append(val)
            grad+=g
        if detail:return np.array(vals)
        w=np.array([2.,2.,1.5,4.,4.,4.,1.])
        penalty=.5*np.sum((x/w)**2)
        derivative=scale*grad/3.+x/w**2
        if soft is not None and locked_std is None:
            z=(value[5]-soft[0])/soft[1]
            penalty+=2.*np.log1p(z*z/4.)
            derivative[5]+=scale[5]*z/(1.+z*z/4.)/soft[1]
        return np.sum(vals)/3.+penalty,derivative
    start=np.zeros(7)
    init=score(start,True)
    sol=minimize(score,start,jac=True,method="L-BFGS-B",bounds=list(zip(lo,hi)),
                 options={"maxiter":65,"maxcor":12,"ftol":1.e-10})
    if not sol.success:raise ValueError("strip_fit_failed")
    estimate=prior+scale*sol.x
    answer,sigma=estimate[:6],float(estimate[6])
    gains=init-score(sol.x,True)
    if not np.isfinite(estimate).all() or np.any(abs(sol.x[:6])>.995*bounds[:6]):
        raise ValueError("strip_bounds")
    for eye in (0,1):
        end=project(answer,n,b,basis,cam,eye)
        hull=cv2.convexHull(end.astype("f"),returnPoints=False).ravel()
        if set(hull)!=set(params[eye]["hull"]):raise ValueError("strip_visibility")
        if np.any(end<2) or np.any(end>np.array(images[0].shape[::-1])-3):raise ValueError("clipped_result")
    sigma_pct=sensitivity(params,answer,n,b,basis,cam,sigma,locked_std)
    info=dict(sigma_pct=sigma_pct,gains=gains.tolist(),steps=int(sol.nit),sigma=sigma,
              clearance=np.minimum(*[separations(v) for v in base]).tolist(),
              samples=[len(p["idx"]) for p in params],locked=locked_std is not None or keep_height,
              soft=soft is not None,change=sol.x[:6].tolist())
    return answer,info
