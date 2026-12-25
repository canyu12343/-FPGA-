"""Training-only two-camera fit for distinct, nearly uniform panels.

A single physical box, shared blur, independent radiance estimates for each
visible face and eye. Raw Q6 is used as an independent corroboration, never
as a synthesized target for the silhouette or to fill a missing measurement.
"""
import cv2
import numpy as np
from visible_faces_v9 import panels,prepare
from rigid_kernels_v9 import edge_integrals,project_jacobian
from plane_model_v7 import mad


def radiance(im,uv,face,points,default):
    """Estimate slow linear shading only from observed deep interior samples."""
    x,y,w,h=cv2.boundingRect(uv[face].astype("f"))
    if x<0 or y<0 or x+w>im.shape[1] or y+h>im.shape[0]:raise ValueError("clipped_face")
    origin=np.r_[x-2,y-2]
    area=np.zeros((h+4,w+4),np.uint8)
    cv2.fillConvexPoly(area,np.rint(16*(uv[face]-origin)).astype("i"),1,shift=4)
    dist=cv2.distanceTransform(area,cv2.DIST_L2,5)
    sy,sx=np.nonzero(dist>max(2.5,min(4.,.60*dist.max())))
    x=sx+origin[0];y=sy+origin[1]
    if len(x)<16:
        return np.full(len(points),float(default[0])),float(default[1]),0
    vals=im[y,x].astype(float)
    center=np.r_[x.mean(),y.mean()]
    m=np.column_stack((x,y))-center
    a=np.column_stack((np.ones(len(x)),m))
    base=np.r_[np.median(vals),0.,0.]
    for k in range(3):
        diff=vals-a@base
        s=max(1.5,float(mad(diff)))
        weight=1./(1.+(diff/(3.*s))**2)
        hess=a.T@(weight[:,None]*a)
        # Allow a well-supported gradient, avoid uncontrolled extrapolation on a narrow panel.
        base=np.linalg.solve(hess+np.diag([0.,len(x)*4.,len(x)*4.]),a.T@(weight*vals))
    spread=max(1.5,float(mad(vals-a@base)))
    drift=(points-center)@base[1:]
    lo,hi=np.percentile(m@base[1:],[0.,100.])
    mu=base[0]+np.clip(drift,lo,hi)
    return mu,spread**2,len(vals)


def samples(im,q,scene,eye,dy):
    seed=prepare(im,q,*scene,eye)
    uv,polys=panels(q,*scene,eye)
    offset=np.r_[0.,eye*dy]
    uv+=offset
    points=seed["points"]
    table=seed["mu"][-1]
    shades,variances,counts=[],[],[]
    for i,poly in enumerate(polys):
        mu,var,n=radiance(im,uv,poly,points,(seed["mu"][i],seed["var"][i]))
        shades.append(mu-table)
        variances.append(var)
        counts.append(n)
    fg=[float(np.median(x)) for x in shades]
    if counts[0]<16 or len(polys)<2 or not any(counts[1:]):raise ValueError("no_observed_side")
    # Intensities and their separability are measured separately in both views.
    if abs(fg[0])<4*np.sqrt(variances[0]):raise ValueError("no_observed_roof")
    contrast=[]
    for i in range(1,len(polys)):
        contrast.append(abs(fg[0]-fg[i])/np.sqrt(variances[0]+variances[i]) if counts[i] else 0.)
    if max(contrast)<3:raise ValueError("no_measured_seam")
    return dict(points=points-offset,polys=polys,blocks=seed["blocks"],
                offset=seed["data"]-table,radiance=shades,variance=variances,counts=counts,
                desk_var=seed["var"][-1],contrast=contrast)


def integral(points,vertices,jac,blur):
    alpha,g,t,normal,z=edge_integrals(points,vertices,blur)
    p=np.einsum("ij,ijk->ik",normal,jac)
    r=np.einsum("ij,ijk->ik",normal,np.roll(jac,-1,axis=0))
    da=-(g*(1.-t))@p-(g*t)@r
    return alpha,np.column_stack((da,-np.sum(z*g,axis=1)))


def eye_terms(obs,q,sigma,scene,eye):
    uv,jac=project_jacobian(q,*scene,eye)
    photometry=np.zeros(len(obs["points"]))
    variance=np.full(len(photometry),1.5**2)
    j=np.zeros((len(variance),7))
    dv=j.copy()
    union=j.copy()
    back=np.ones(len(variance))
    for face,shade,var in zip(obs["polys"],obs["radiance"],obs["variance"]):
        a,g=integral(obs["points"],uv[face],jac[face],sigma)
        photometry+=shade*a
        j+=shade[:,None]*g
        variance+=var*a**2
        dv+=(var*a)[:,None]*g
        union+=g
        back-=a
    variance+=obs["desk_var"]*back**2
    dv-=(obs["desk_var"]*back)[:,None]*union
    residual=obs["offset"]-photometry
    square=residual*residual
    ratio=square/variance
    nu=5.
    weight=(nu+1.)/(nu*variance+square)
    loss=.5*np.log(variance)+.5*(nu+1.)*np.log1p(ratio/nu)
    score=-(weight*residual)[:,None]*j+((1.-weight*square)/variance)[:,None]*dv
    information=(j.T*np.minimum(weight,1./variance))@j+2.*(dv.T/variance**2)@dv
    return float(loss.sum()),score,information


def sensitivity(q,data,terms,prior):
    fisher=prior.copy()
    scores=prior.copy()
    for item,(_,g,H) in zip(data,terms):
        cl=np.zeros((int(item["blocks"].max())+1,7))
        np.add.at(cl,item["blocks"],g)
        scores+=cl.T@cl/(4.**2)
        fisher+=H/4.
    cov=np.linalg.inv(fisher)
    robust=cov@scores@cov
    j=np.zeros((4,7))
    for i,a in enumerate([3,4,5] if q[3]>=q[4] else [4,3,5]):
        j[i,a]=1./q[a]
    j[-1]=j[:3].sum(axis=0)
    var=np.maximum(np.diag(j@cov@j.T),np.diag(j@robust@j.T))
    if not np.isfinite(var).all() or min(var)<=0:raise ValueError("incomplete_geometry")
    return (np.sqrt(var)*100.).tolist()


def fit(images,q,scene,dy):
    if abs(dy)>=.5 or not np.isfinite(q).all():raise ValueError("bad_seed")
    data=[samples(im,q,scene,e,dy) for e,im in enumerate(images)]
    n,b,basis,cam=scene
    z=(basis@q[:2]+n*(q[5]*.5-b))[2]
    px=z/cam[0]
    scale=np.r_[px,px,px/max(q[3:]),px,px,px,.22]
    origin=np.r_[q,.85]
    def objective(x):
        v=origin+scale*x
        if min(v[3:6])<=3 or v[5]>=b-3 or not .42<v[6]<1.7:raise ValueError("bounds")
        t=[eye_terms(par,v[:6],v[6],scene,e) for e,par in enumerate(data)]
        h=sum(k[2] for k in t)/4.
        g=sum(k[1].sum(axis=0) for k in t)/4.
        value=sum(k[0] for k in t)/4.
        return value+.5*x@reg@x,scale*g+reg@x,h*np.outer(scale,scale)+reg,t
    reg=np.diag(1./np.array([4.,4.,3.,6.,6.,6.,1.])**2)
    x=np.zeros(7)
    val,g,h,terms=objective(x)
    start=np.array([t[0] for t in terms])
    mu=.01
    converged=False
    for step in range(28):
        diag=np.maximum(np.diag(h),.1)
        move=-np.linalg.solve(h+mu*np.diag(diag),g)
        if np.max(np.abs(move))>1.5:move*=1.5/np.max(np.abs(move))
        if np.max(np.abs(move))<.00025 and mu<.5:
            converged=True
            break
        try:
            new=x+move
            residual,a,B,result=objective(new)
        except ValueError:
            mu*=5
            continue
        if residual>=val:
            mu*=5
            continue
        if val-residual<1.e-5 and mu<.5:converged=True
        x=new
        val,g,h,terms=residual,a,B,result
        mu=max(1.e-6,mu/3.)
        if converged:break
    if not converged:raise ValueError("panel_convergence")
    value=origin+scale*x
    q1,blur=value[:6],float(value[6])
    if not .46<blur<1.6:raise ValueError("blur_bound")
    gains=start-np.array([k[0] for k in terms])
    for e,j in enumerate(data):
        uv,polys=panels(q1,*scene,e)
        if len(polys)!=len(j["polys"]) or any(not np.array_equal(a,b) for a,b in zip(polys,j["polys"])):
            raise ValueError("occlusion_change")
        uv+=[0.,dy*e]
        if np.any(uv<3) or np.any(uv>np.array(images[e].shape[::-1])-4):raise ValueError("clipped_facet")
    prior=np.zeros((7,7));prior[-1,-1]=1./scale[-1]**2
    sigma=sensitivity(q1,data,terms,prior)
    return q1,dict(blur=blur,steps=step+1,gains=gains.tolist(),sigma_pct=sigma,
                   contrast=[s["contrast"] for s in data],observed_panels=[s["counts"] for s in data],
                   shift_in_pixels=x[:6].tolist())

