"""Rigid, visible-face photometry and measured inverse-depth residuals.

Both eyes share one six-parameter cuboid on the measured support. Each eye
estimates the radiance distribution of its visible facets from its own image.
No reference colors, known dimensions, camera angle or distance are supplied.
"""
import numpy as np
import cv2
from scipy.optimize import minimize
from silhouette_v71 import project,rot
from contour_psf_v9 import vertex_grad,pixel_terms
from metrology_v6 import canonicalize_pair
from observed_cuboid_v9 import camera_rays
from plane_model_v7 import mad


def panels(q,n,b,basis,cam,eye):
    """Counter-clockwise projected polygons. Right camera observes different facets."""
    view=np.array([cam[4]*eye,0.,0.])
    if b+view@n<=q[5]:raise ValueError("roof_not_visible")
    c=(q[:2]-view@basis)@rot(q[2])
    faces=[[1,3,7,5]]
    for i,options in enumerate((([0,1,3,2],[4,5,7,6]),([0,1,5,4],[2,3,7,6]))):
        if abs(c[i])>q[3+i]*.5:faces.append(options[int(c[i]<0.)])
    uv=project(q,n,b,basis,cam,eye)
    polys=[]
    for face in faces:
        p=uv[face].astype("f")
        if abs(cv2.contourArea(p,oriented=True))<.1:raise ValueError("tangent_panel")
        polys.append(np.array(face if cv2.contourArea(p,oriented=True)>0 else face[::-1]))
    return uv,polys


def entrance_jac(q,rays,fb,basis,n,b):
    """Intersection with the front of each entering half-space, disparity in pixels."""
    if b<=q[5]:raise ValueError("camera_at_roof")
    R=rot(q[2])
    c=q[:2]@R
    u=rays@(basis@R)
    pred=-(fb/(b-q[5]))*(rays@n)
    jac=np.zeros((len(pred),6))
    jac[:,5]=pred/(b-q[5])
    for i,x in enumerate(c):
        den=x-np.sign(x)*q[3+i]/2
        if x*den<=0:continue
        depth=(fb/den)*u[:,i]
        nearer=depth<pred
        slope=depth[nearer]/den
        jac[nearer]=0.
        jac[nearer,:2]=-slope[:,None]*R[:,i]
        jac[nearer,2]=(1.-2*i)*(fb*u[nearer,1-i]/den-slope*c[1-i])
        jac[nearer,3+i]=.5*np.sign(x)*slope
        pred[nearer]=depth[nearer]
    return pred,jac


def _mask(poly,size,origin):
    image=np.zeros(size,np.uint8)
    cv2.fillConvexPoly(image,np.rint((poly-origin)*16).astype("i"),1,shift=4)
    return image


def _level(v):
    if len(v)<12:raise ValueError("unobserved_panel")
    lo,hi=np.percentile(v,[4.,96.])
    vals=np.clip(v.astype(float),lo,hi)
    return float(vals.mean()),max(2.25,float(vals.var()))


def prepare(img,q,n,b,basis,cam,eye):
    uv,polys=panels(q,n,b,basis,cam,eye)
    h,w=img.shape
    if np.any(uv<2.) or np.any(uv>[w-3,h-3]):raise ValueError("partial_box")
    x0,y0=np.maximum(0,np.floor(uv.min(axis=0)-28).astype(int))
    x1,y1=np.minimum([w,h],np.ceil(uv.max(axis=0)+29).astype(int))
    im=img[y0:y1,x0:x1]
    hull=cv2.convexHull(uv.astype('f')).reshape(-1,2)
    mask=_mask(hull,im.shape,[x0,y0])
    dist=lambda v:cv2.distanceTransform(v,cv2.DIST_L2,5)
    inside,outside=dist(mask),dist(1-mask)
    bg=im[(outside>6)&(outside<26)]
    fg=im[inside>min(4.,.45*inside.max())]
    if len(bg)<150 or len(fg)<25:raise ValueError("insufficient_surface")
    floor=_level(bg)
    body=_level(fg)
    bands=(outside<5.5)&(inside<5.5)
    levels=[]
    pixels=[]
    for poly in polys:
        ink=_mask(uv[poly],im.shape,[x0,y0])
        deep=dist(ink)
        samples=im[(deep>min(3.75,.58*deep.max()))&(inside>2.)]
        if len(samples)>=24 and deep.max()>2.2:
            levels.append(_level(samples))
            pixels.append(len(samples))
        else:
            levels.append(body)
            pixels.append(0)
        bands|=(deep>0)&(deep<4.5)
    if max(abs(m-floor[0]) for m,v in levels)<9:raise ValueError("no_contrast")
    y,x=np.nonzero(bands)
    if len(y)<64:raise ValueError("few_edge_rays")
    # Uniform subsampling in raster order, avoiding resonant integer strides.
    ids=np.floor(np.arange(min(len(y),2400))*(len(y)/min(len(y),2400))).astype(int)
    y,x=y[ids],x[ids]
    points=np.column_stack((x+x0,y+y0))
    blocks=np.unique((y//6)*(w+1)+x//6,return_inverse=True)[1]
    levels=np.array(levels+[floor])
    return dict(points=points,polys=polys,mu=levels[:,0],var=levels[:,1],pixels=pixels,
                data=im[y,x].astype(float),blocks=blocks)


def integrate(points,uv,j,poly,sigma):
    a,g,t,normal,z=pixel_terms(points,uv[poly],sigma)
    move=np.einsum("ij,ijk->ik",normal,j[poly])
    other=np.einsum("ij,ijk->ik",normal,np.roll(j[poly],-1,axis=0))
    da=np.column_stack((-(g*(1.-t))@move-(g*t)@other,-np.sum(z*g,axis=1)))
    return a,da


def eye_cost(par,q,n,b,basis,cam,eye,sigma,information=False):
    uv,j=vertex_grad(q,n,b,basis,cam,eye)
    mean=np.full(len(par["points"]),par["mu"][-1])
    var=np.full(len(mean),2.25)
    back=np.ones(len(mean))
    J=np.zeros((len(mean),7))
    A=J.copy()
    V=J.copy()
    for i,p in enumerate(par["polys"]):
        alpha,da=integrate(par["points"],uv,j,p,sigma)
        mu=par["mu"][i]-par["mu"][-1]
        mean+=alpha*mu
        var+=par["var"][i]*alpha**2
        J+=mu*da
        V+=(alpha*par["var"][i])[:,None]*da
        A+=da
        back-=alpha
    var+=par["var"][-1]*back**2
    V-=(par["var"][-1]*back)[:,None]*A
    r=par["data"]-mean
    nu=5.
    sq=r*r
    denom=nu*var+sq
    weight=(nu+1)/denom
    cost=.5*np.log(var)+.5*(nu+1)*np.log1p(sq/(nu*var))
    g=-(weight*r)[:,None]*J+((1-weight*sq)/var)[:,None]*V
    if information:
        info=(J.T*np.minimum(weight,1./var))@J+2*(V.T/var**2)@V
        cl=np.zeros((int(par["blocks"].max())+1,7))
        np.add.at(cl,par["blocks"],g)
        return info,cl.T@cl
    return float(cost.sum()),g.sum(axis=0)

def depth_samples(q,n,b,basis,cam,disp,frac,conf,sd):
    uv=project(q,n,b,basis,cam,0)
    h,w=disp.shape
    x0,y0=np.maximum(0,np.floor(uv.min(axis=0)-2).astype(int))
    x1,y1=np.minimum([w,h],np.ceil(uv.max(axis=0)+3).astype(int))
    hull=cv2.convexHull(uv.astype('f')).reshape(-1,2)
    mask=_mask(hull,(y1-y0,x1-x0),[x0,y0])
    dist=cv2.distanceTransform(mask,cv2.DIST_L2,5)
    crop=np.s_[y0:y1,x0:x1]
    c=conf[crop] if conf is not None else None
    d,ok,_,_=canonicalize_pair(disp[crop],frac,cam[5],c,True)
    if c is not None:ok&=(c&16)==0
    fb=cam[0]*cam[4]
    ok&=(d>fb/12000)&(d<fb/120)
    inner=ok&(dist>min(5.,.35*dist.max()))
    if inner.sum()<40:raise ValueError("not_enough_measured_pixels")
    rays=camera_rays((h,w),*cam[:4])[crop]
    k=inner.sum()
    sub=np.floor(np.arange(min(2000,k))*(k/min(2000,k))).astype(int)
    sample=rays[inner][sub].astype(float)
    obs=d[inner][sub].astype(float)
    sigma=max(1./(2**frac*np.sqrt(12)),sd)
    # The matcher correlates neighbouring samples. Treat roughly one
    # match per independent patch as information. Reject strong outliers.
    eff=min(1.,k/len(sub)/36.)
    pred=entrance_jac(q,sample,fb,basis,n,b)[0]
    agreement=np.mean(abs(pred-obs)<4*sigma)
    eff*=np.clip(agreement/.6,.01,1.)**2
    return sample,obs,sigma,eff


def depth_cost(data,q,n,b,basis,fb,information=False):
    rays,obs,sigma,eff=data
    pred,j=entrance_jac(q,rays,fb,basis,n,b)
    r=(pred-obs)/sigma
    factor=eff*5./(4.+r*r)
    if information:return (j.T*factor)@j/sigma**2
    return 2.5*eff*np.log1p(.25*r*r).sum(),((r*factor)@j)/sigma


def fit(images,q,n,b,basis,cam,disp,frac,conf,noise,soft=None):
    eyes=[prepare(im,q,n,b,basis,cam,e) for e,im in enumerate(images)]
    sampled=depth_samples(q,n,b,basis,cam,disp,frac,conf,noise)
    fb=cam[0]*cam[4]
    mm_px=np.sqrt(q[0]**2+q[1]**2+(b-.5*q[5])**2)/cam[0]
    scale=np.r_[mm_px,mm_px,mm_px/max(q[3:]),mm_px,mm_px,mm_px,.22]
    start=np.r_[q,.85]
    bounds=np.array([4.,4.,3.,8.,8.,8.,4.])
    lo=np.maximum(-bounds,(np.r_[-np.inf,-np.inf,-np.inf,3.,3.,3.,.42]-start)/scale)
    hi=bounds.copy()
    hi[5]=min(hi[5],(b-3.-q[5])/scale[5])
    w=np.array([2.,2.,1.5,4.,4.,4.,1.])
    corr=4.
    def score(x,details=False):
        u=start+scale*x
        terms=[]
        grad=np.zeros(7)
        for eye in (0,1):
            cost,g=eye_cost(eyes[eye],u[:6],n,b,basis,cam,eye,u[6])
            terms.append(cost)
            grad+=g/corr
        val,dg=depth_cost(sampled,u[:6],n,b,basis,fb)
        if details:return np.array(terms+[val])
        grad[:6]+=dg
        val+=sum(terms)/corr+.5*np.sum((x/w)**2)
        if soft is not None:
            z=(u[5]-soft[0])/soft[1]
            val+=2.*np.log1p(z*z/4.)
            grad[5]+=z/(1.+z*z/4.)/soft[1]
        return val,grad*scale+x/w**2
    x=np.zeros(7)
    init=score(x,True)
    sol=minimize(score,x,jac=True,method="L-BFGS-B",bounds=list(zip(lo,hi)),
                 options={"maxiter":65,"maxcor":12,"ftol":1.e-10})
    if not sol.success:raise ValueError("face_convergence")
    answer=start+sol.x*scale
    qout=answer[:6]
    sigma=float(answer[6])
    if np.any(np.abs(sol.x[:6])>.995*bounds[:6]) or not np.isfinite(answer).all():
        raise ValueError("face_bounds")
    info=np.zeros((7,7))
    score_cov=info.copy()
    prior=info.copy()
    prior[6,6]=1/.22**2
    if soft is not None:prior[5,5]=1./(soft[1]**2+(qout[5]-soft[0])**2/4.)
    for e in (0,1):
        uv,polys=panels(qout,n,b,basis,cam,e)
        if np.any(uv<2.) or np.any(uv>np.array(images[0].shape[::-1])-3):raise ValueError("clipped_result")
        if not np.array_equal(polys,eyes[e]["polys"]):raise ValueError("visibility_changed")
        I,S=eye_cost(eyes[e],qout,n,b,basis,cam,e,sigma,True)
        info+=I/corr
        score_cov+=S/(corr*corr)
    prior[:6,:6]+=depth_cost(sampled,qout,n,b,basis,fb,True)
    cov=np.linalg.inv(info+prior)
    jac=np.zeros((4,7))
    for index,k in enumerate([3,4,5] if qout[3]>=qout[4] else [4,3,5]):jac[index,k]=1/qout[k]
    jac[3]=jac[:3].sum(axis=0)
    robust=cov@(score_cov+prior)@cov
    var=np.maximum(np.diag(jac@cov@jac.T),np.diag(jac@robust@jac.T))
    if not np.isfinite(var).all() or min(var)<=0:raise ValueError("singular_projection")
    report=dict(sigma_pct=(100*np.sqrt(var)).tolist(),sigma=sigma,steps=int(sol.nit),
                gains=(init-score(sol.x,True)).tolist(),panel_means=[x["mu"].tolist() for x in eyes],
                panel_pixels=[x["pixels"] for x in eyes],soft=soft is not None,
                depth_weight=float(sampled[-1]),change=sol.x[:6].tolist())
    return qout,report

