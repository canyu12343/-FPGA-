"""Local binocular silhouette registration using a stationary empty reference.

The model integrates the projected visible half spaces with an estimated
optical blur. The foreground texture is unknown, so its measured within-face
scatter enters a robust likelihood, rather than a binary silhouette threshold.
"""
import numpy as np
import cv2
from scipy.special import ndtr,owens_t
from scipy.optimize import minimize
from silhouette_v71 import project
from plane_model_v7 import mad


def prepare_eye(img,reference,noise,uv,band=6):
    h,w=img.shape
    hull=cv2.convexHull(uv.astype("f"),returnPoints=False).ravel()
    if len(hull)<4:raise ValueError("no_contour")
    x0,y0=np.maximum(0,np.floor(uv.min(axis=0)).astype(int)-band-3)
    x1,y1=np.minimum([w,h],np.ceil(uv.max(axis=0)).astype(int)+band+4)
    if min(x1-x0,y1-y0)<12:raise ValueError("no_image_support")
    crop=np.s_[y0:y1,x0:x1]
    mask=np.zeros((y1-y0,x1-x0),np.uint8)
    cv2.fillConvexPoly(mask,np.rint((uv[hull]-[x0,y0])*16).astype("i"),1,shift=4)
    inside=cv2.distanceTransform(mask,cv2.DIST_L2,5)
    outside=cv2.distanceTransform(1-mask,cv2.DIST_L2,5)
    fg=img[crop][inside>min(4.,.45*inside.max())].astype(float)
    if len(fg)<24:raise ValueError("no_interior")
    y,x=np.nonzero((inside<=band)&(outside<=band))
    y+=y0
    x+=x0
    sample=np.stack((x,y),axis=1)
    bg=reference[y,x].astype(float)
    low,high=np.percentile(fg,[3,97])
    mu=float(np.mean(fg.clip(low,high)))
    scatter=max(6.,float(np.std(fg.clip(low,high))))
    data=img[y,x].astype(float)-bg
    return sample,hull,mu-bg,data,scatter,max(1.,noise)


def pixel_terms(pts,uv,sigma):
    # Exact normal derivative of a moving edge at any ray projection t.
    end=np.roll(uv,-1,axis=0)
    t=end-uv
    length=np.linalg.norm(t,axis=1)
    if length.min()<.10:raise ValueError("collapsed_edge")
    n=np.column_stack((-t[:,1],t[:,0]))/length[:,None]
    origin=np.sum(n*uv,axis=1)
    z=(pts@n.T-origin)/sigma
    # The edge half spaces are correlated at shallow/short corners.
    # Integrate a 2D Gaussian over the projected polygon by Green's theorem.
    # Each straight boundary contributes an angular integral minus Owen's T.
    along=((pts@t.T-np.sum(uv*t,axis=1))/length)/sigma
    low=-along
    high=length/sigma-along
    zmin=np.min(z,axis=1)
    alpha=ndtr(zmin)
    near=(zmin>-7.)&((z<7.).sum(axis=1)>1)
    nz=z[near]
    inv=np.divide(1.,nz,out=np.zeros_like(nz),where=(nz!=0.))
    def segment(q):
        u=q*inv
        return np.arctan(u)*(.5/np.pi)-owens_t(nz,u)
    alpha[near]=(segment(high[near])-segment(low[near])).sum(axis=1)
    # Variation with each projected endpoint is an integral over the
    # boundary, weighted by linear interpolation between the endpoints.
    def density(x):return .3989422804014327*np.exp(-.5*x*x)
    mass=ndtr(high)-ndtr(low)
    grad=density(z)*mass/sigma
    mean=np.divide(density(low)-density(high),mass,out=np.zeros_like(mass),where=mass>1e-13)
    frac=(along+mean)*sigma/length
    return alpha,grad,frac,n,z


def score_eye(params,uv,sigma):
    pts,hull,gap,data,texture,noise=params
    alpha,grad,frac,n,z=pixel_terms(pts,uv[hull],sigma)
    r=data-alpha*gap
    # Student t with the observed image noise and area-dependent texture.
    var=noise**2+(texture*alpha)**2
    nu=5.
    sq=r*r
    div=nu*var+sq
    score=.5*np.log(var)+.5*(nu+1)*np.log1p(sq/(nu*var))
    d_da=-(nu+1)*r*gap/div+(1-(nu+1)*sq/div)*texture**2*alpha/var
    ds=grad*d_da[:,None]
    w0=np.sum(ds*(1-frac),axis=0)
    w1=np.sum(ds*frac,axis=0)
    du=-w0[:,None]*n-np.roll(w1[:,None]*n,1,axis=0)
    output=np.zeros_like(uv)
    output[hull]=du
    return score.sum(),output,-np.sum(z*ds)


def vertex_grad(q,n,b,basis,cam,eye):
    base=project(q,n,b,basis,cam,eye)
    j=np.empty((8,2,6))
    for k in range(6):
        step=1e-6 if k==2 else 1e-4
        u=q.copy()
        u[k]+=step
        j[:,:,k]=(project(u,n,b,basis,cam,eye)-base)/step
    return base,j


def separations(uv):
    """Projected edge length *normal to* its adjacent faces in pixels."""
    hull=cv2.convexHull(uv.astype("f"),returnPoints=False).ravel()
    t=np.roll(uv[hull],-1,axis=0)-uv[hull]
    size=np.linalg.norm(t,axis=1)
    if size.min()<.10:raise ValueError("collapsed_edge")
    n=np.column_stack((-t[:,1],t[:,0]))/size[:,None]
    before=abs(np.sum(t*np.roll(n,1,axis=0),axis=1))
    after=abs(np.sum(t*np.roll(n,-1,axis=0),axis=1))
    clearance=np.minimum(before,after)
    axis=hull^np.roll(hull,-1)
    return np.array([np.mean(clearance[axis==k]) if (axis==k).sum()>=2 else 0. for k in [4,2,1]])


def uncertainty(params,q,n,b,basis,cam,sigma,stereo_unc=None):
    """Conditional local sensitivity. Calibration and shape bias are excluded.
    This diagnostic cannot certify a physical size or a coverage probability.
    """
    matrix=np.zeros((7,7))
    for eye,(pts,hull,gap,data,texture,noise) in enumerate(params):
        uv,j=vertex_grad(q,n,b,basis,cam,eye)
        alpha,g,t,normal,z=pixel_terms(pts,uv[hull],sigma)
        move=np.einsum("ij,ijk->ik",normal,j[hull])
        other=np.einsum("ij,ijk->ik",normal,np.roll(j[hull],-1,axis=0))
        jac=np.column_stack((-(g*(1.-t))@move-(g*t)@other,-np.sum(z*g,axis=1)))
        var=noise**2+(texture*alpha)**2
        # Downweight inconsistent radiance, integrate a correlation footprint.
        residual=data-alpha*gap
        precision=gap**2/(var+residual**2/5.)
        matrix+=(jac.T*precision)@jac/max(1.,4*np.pi*sigma**2)
    if stereo_unc is not None:
        matrix[5,5]+=1./max(.01,stereo_unc)**2
    matrix[6,6]+=1./.2**2
    cov=np.linalg.inv(matrix)
    if not np.isfinite(cov).all() or np.min(np.linalg.eigvalsh(cov))<=0:
        raise ValueError("PSF_underconstrained")
    order=np.array([3,4,5] if q[3]>=q[4] else [4,3,5])
    delta=cov[order[:,None],order]/np.outer(q[order],q[order])
    return (100.*np.sqrt(np.r_[np.diag(delta),np.sum(delta)])).tolist()


def refine_psf(images,refs,stats,q,n,b,basis,cam,lock=False,stereo_unc=None):
    base=q.copy()
    uv=[project(q,n,b,basis,cam,e) for e in (0,1)]
    clearance=np.minimum(*[separations(u) for u in uv])
    # At a grazing or almost collinear corner, changing height is almost
    # indistinguishable from changing a base dimension. Keep the stereo
    # height if its two contour transitions are closer than one PSF FWHM.
    reason="stereo" if lock else "none"
    if not lock and clearance[-1]<2.355*.85:
        reason="foreshortening"
        lock=True
    params=[prepare_eye(images[e],refs[e],stats["eyes"][e]["sigma"],uv[e]) for e in (0,1)]
    mm_px=np.sqrt(np.dot(q[:2],q[:2])+(b-q[5]*.5)**2)/cam[0]
    scale=np.r_[mm_px,mm_px,mm_px/max(q[3:]),mm_px,mm_px,mm_px]
    bounds=np.array([6.,6.,4.,12.,12.,12.])
    lo=np.maximum(-bounds,(np.r_[-np.inf,-np.inf,-np.inf,3.,3.,3.]-q)/scale)
    hi=bounds.copy()
    hi[5]=min(hi[5],(b-3.-q[5])/scale[5])
    vertical_bounds=lo[5],hi[5]
    if lock:lo[5]=hi[5]=0
    if np.any(lo>0) or np.any(hi<0):raise ValueError("PSF_bounds")
    def evaluate(x):
        u=base+x[:6]*scale
        sigma=.85+.2*x[6]
        cost=.5*np.sum((x[:6]/bounds)**2)+.5*x[6]**2
        derivative=np.r_[x[:6]/bounds**2,x[6]]
        for eye in range(2):
            p,jac=vertex_grad(u,n,b,basis,cam,eye)
            v,du,dw=score_eye(params[eye],p,sigma)
            cost+=v
            derivative[:6]+=np.sum(jac*du[:,:,None],axis=(0,1))*scale
            derivative[6]+=dw*.2
        return cost,derivative
    start=np.zeros(7)
    original=evaluate(start)[0]
    sol=minimize(evaluate,start,jac=True,method="L-BFGS-B",bounds=list(zip(lo,hi))+[(-2.25,4.)],
                 options={"maxiter":65,"maxcor":10,"ftol":1.e-10})
    gains=None
    if reason=="foreshortening" and sol.success:
        # A compressed first estimate can itself conceal the vertical edge.
        # Release its height only if both views favor the free-height model.
        lo[5],hi[5]=vertical_bounds
        alt=minimize(evaluate,sol.x,jac=True,method="L-BFGS-B",bounds=list(zip(lo,hi))+[(-2.25,4.)],
                     options={"maxiter":65,"maxcor":10,"ftol":1.e-10})
        def penalties(opt):
            u=base+opt.x[:6]*scale
            return np.array([score_eye(params[e],project(u,n,b,basis,cam,e),.85+.2*opt.x[6])[0]
                             for e in range(2)])
        vals=penalties(sol)-penalties(alt)
        gains=vals.tolist()
        # Sensor neighbors are correlated by the optics. Approximate the
        # independent sample area via 1 / integral(G_sigma^2).
        correlation_area=4.*np.pi*(.85+.2*alt.x[6])**2
        if alt.success and vals.min()>1.92*correlation_area and not np.any(abs(alt.x[:6])>.995*bounds):
            sol=alt
            reason="two_view_gain"
            lock=False
    answer=base+sol.x[:6]*scale
    improvement=original-sol.fun
    if not sol.success or not np.isfinite(answer).all() or improvement<0:raise ValueError("PSF_convergence")
    if np.any(abs(sol.x[:6])>.995*bounds):raise ValueError("PSF_displacement")
    for eye in range(2):
        hull=cv2.convexHull(project(answer,n,b,basis,cam,eye).astype("f"),returnPoints=False).ravel()
        if set(hull)!=set(params[eye][1]):raise ValueError("PSF_visibility")
    sensitivity=uncertainty(params,answer,n,b,basis,cam,.85+.2*sol.x[6],stereo_unc)
    return answer,dict(sigma_pct=sensitivity,cost_drop=float(improvement),steps=int(sol.nit),sigma=float(.85+.2*sol.x[6]),
                       lock=bool(lock),reason=reason,gains=gains,clearance=clearance.tolist(),prior=base.tolist(),movement=sol.x[:6].tolist())

