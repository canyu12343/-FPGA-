"""Offline geometry on a fixed, rectified stereo rig with an empty observation.

A blurred opaque body *replaces* the visible desk. Jointly solve six metric
pose parameters and one common optical spread. Unknown face brightness and
a weak linear illumination field are eliminated separately in each image.
Only measured Q6 establishes metric support. No object priors or dimensions
are inferred from a file name, the CAD model or the reference exposure.
"""
from silhouette_seed_v10 import np,cv2,geometry,unpack,project_jacobian,need,FAIL
from rigid_kernels_v9 import edge_integrals
from rigid_stereo_fit_v9 import observations,constraint
from visible_faces_v9 import panels
from mixed_panel_v9 import assemble,design
from .empty_support import seed

def removed(pts,vertices,jac,sigma,level,slopes):
    """Integral of a locally affine background over the occluded silhouette.

    With A = K * mask and a symmetric Gaussian K, the first spatial moment
    of the covered part, about the detector pixel, is sigma^2 grad(A).
    The endpoint terms below retain both moments on each finite segment.
    """
    A,g,t,n,z=edge_integrals(pts,vertices,sigma)
    delta=np.roll(vertices,-1,axis=0)-vertices
    proj=np.einsum("ij,ijk->ik",n,jac)
    end=np.einsum("ij,ijk->ik",n,np.roll(jac,-1,axis=0))
    gn=slopes@n.T
    gt=slopes@delta.T
    L=np.linalg.norm(delta,axis=1)
    u=(pts@delta.T-(vertices*delta).sum(1))/(L*L)
    lo=-u*L/sigma
    hi=lo+L/sigma
    def phi(r):return .3989422804014327*np.exp(-.5*r*r)
    tail=phi(z)/sigma*(lo*phi(lo)-hi*phi(hi))
    t_var=np.maximum(0.,(g+tail)*(sigma/L)**2-g*(t-u)**2)
    brightness=level[:,None]+gt*(t-u)-sigma*z*gn
    l=g*(1.-t)*brightness-gt*t_var
    r=g*t*brightness+gt*t_var
    value=level*A+sigma*sigma*(g*gn).sum(1)
    grad=-l@proj-r@end
    blur=-level*(z*g).sum(1)+sigma*(gn*(g*(1.+z*z)+tail)).sum(1)
    return value,np.column_stack((grad,blur))

def sampling(im,back,p0,sc,eye,rec,order):
    dy=rec["desk"]["shift_y_px"]
    o=design(im,p0,sc,eye,dy)
    x,y=np.rint(o["pts"]+[0.,eye*dy]).astype(int).T
    b=back[y,x].astype(float)
    # On subpixel shifts preserve the frame coordinates, including right-eye dy.
    slopes=np.zeros((len(x),2))
    if order:
        for i in range(2):
            slopes[:,i]=cv2.Sobel(back,cv2.CV_32F,1-i,i,ksize=3,scale=.125)[y,x]
    n=len(o["faces"])
    s=max(2.,float(rec["reference"][eye]["noise"]))
    o.update(y=im[y,x].astype(float)-b,back=b,slopes=slopes,order=order,
        sd=max(s,min(17.,o["photosigma"])),prior=np.diag([1./42**2]*n+[1./8**2]*2),
        level=np.r_[np.full(n,o["body"]),0.,0.])
    return o

def regression(A,y,sd,prior,mean):
    nu=4.
    w=np.full(len(A),1./sd**2)
    beta=mean
    for i in range(28):
        G=A.T*w
        gram=G@A+prior
        new=np.linalg.solve(gram,G@y+prior@mean)
        de=max(abs(new-beta))
        beta=new
        r=A@beta-y
        w=(nu+1.)/(nu*sd**2+r*r)
        if de<.00005:break
    need(de<.025,"radiance_unstable")
    b=beta-mean
    loss=.5*((nu+1.)*np.log1p((r/sd)**2/nu).sum()+b@prior@b)
    return loss,w,r,beta

def photometric(o,v,sc,eye):
    X,d,area=assemble(o,v,sc,eye)
    n=len(o["faces"])
    uv,J=project_jacobian(v[:6],*sc,eye)
    # Only positive oriented, still visible panels may take part in a trial.
    index=cv2.convexHull(uv.astype("f"),clockwise=False,returnPoints=False).ravel()
    if o["order"]:
        m,j=removed(o["pts"],uv[index],J[index],v[6],o["back"],o["slopes"])
    else:
        m=o["back"]*area
        j=o["back"][:,None]*d.sum(1)
    loss,w,r,beta=regression(X,o["y"]+m,o["sd"],o["prior"],o["level"])
    contrast=beta[:n]+(o["relative"]@beta[n:])[:,None]
    T=np.einsum("ifp,if->ip",d,contrast)-j
    G=T.T*w
    K=G@X
    projected=np.linalg.solve((X.T*w)@X+o["prior"],K.T)
    info=G@T-K@projected
    # Cluster scores by 5x5 patch. Texture correlation must not produce a
    # spurious gain from counting every pixel as an independent exposure.
    W=(T-X@projected)*(w*r)[:,None]
    groups=np.zeros((o["block_count"],7))
    np.add.at(groups,o["blocks"].ravel(),W)
    return dict(loss=float(loss),g=G@r,H=info,S=groups.T@groups,
                beta=beta.tolist(),mad=float(np.median(abs(r))),pixels=int(len(r)),sigma=float(o["sd"]))

def solve(images,blank,rec,p0,obs,order,blur=.96):
    sc=unpack(rec["table"])
    eyes=[sampling(a,b,p0,sc,i,rec,order) for i,(a,b) in enumerate(zip(images,blank))]
    start=[project_jacobian(p0,*sc,i)[0] for i in range(2)]
    scale=geometry(p0,sc)[0][2]/sc[-1][0]
    scale=np.r_[np.array([1.,1.,1./max(p0[3:]),1.,1.,1.])*scale,.23]
    def objective(p):
        need(np.isfinite(p).all() and min(p[3:6])>2.5 and p[5]<sc[1]-3. and
             .38<p[6]<1.95,"bad_extent")
        data=[]
        move=0.
        for i,o in enumerate(eyes):
            uv,f=panels(p[:6],*sc,i)
            need(len(f)==len(o["faces"]) and all(np.array_equal(u,v) for u,v in zip(f,o["faces"])),
                 "changed_visibility")
            need((uv>=4.).all() and (uv<np.array(images[0].shape[::-1])-5.).all(),"clipped")
            move=max(move,float(np.linalg.norm(uv-start[i],axis=1).max()))
            need(move<7.,"unbounded_motion")
            data.append(photometric(o,p,sc,i))
        loss,g,H,S=[sum(u[k] for u in data)/(9. if k=="S" else 3.) for k in ("loss","g","H","S")]
        for m in obs:
            r,j=constraint(p[:6],sc,m)
            w=1./np.hypot(1.,r/2.5)
            loss+=6.25*(1./w-1.)
            g+=w*r*j
            H+=w*np.outer(j,j)
            S+=max(w,(w*r)**2)*np.outer(j,j)
        return loss,g,H,S,data,move
    v=np.r_[p0,blur]
    val,g,H,S,terms,move=objective(v)
    initial=[t["loss"] for t in terms]
    lm=.01
    done=False
    gains=0
    for i in range(28):
        M=H*scale*scale[:,None]
        step=-np.linalg.solve(M+np.diag(lm*np.maximum(.05,np.diag(M))),scale*g)
        mag=max(abs(step))
        if mag<.001 and lm<.5:
            done=True
            break
        fit=v+scale*step/max(1.,mag/1.25)
        try:trial=objective(fit)
        except FAIL:
            lm*=5.
            if lm>100:break
            continue
        gain=val-trial[0]
        if gain<=0.:
            lm*=5.
            if lm>100:break
            continue
        gains+=1
        v=fit
        val,g,H,S,terms,move=trial
        if lm<.5 and mag<.02 and gain<.001:
            done=True
            break
        lm=max(.0001,lm/3.)
    need(gains>0 or done,"fit_not_improved")
    inv=np.linalg.inv(H)
    sd=np.sqrt(np.maximum(0.,np.maximum(np.diag(inv),np.diag(inv@S@inv))))
    need(np.isfinite(sd).all(),"ill_conditioned")
    return v[:6],dict(steps=i+1,converged=done,accepted=gains,movement_px=move,
        blur=float(v[6]),uncertainty=sd.tolist(),gain=[float(a-t["loss"]) for a,t in zip(initial,terms)],
        eyes=[{k:t[k] for k in ("mad","sigma","pixels","beta")} for t in terms],
        residuals=[constraint(v[:6],sc,m)[0] for m in obs])

def estimate(images,q,c,cam,reference,order=1,anchor=True):
    rec,blank=seed(images,q,c,cam,reference)
    sc=unpack(rec["table"])
    p=np.array(rec["start"])
    try:
        obs,bad=observations(images,q,c,sc,p,rec["sigma"],rec["desk"]) if anchor else ([],{})
    except FAIL as exc:obs,bad=[],str(exc)
    fit,diag=solve(images,blank,rec,p,obs,order)
    return dict(start=rec,fit=fit.tolist(),stats=diag,obs=obs,missing=bad,field_verified=False)

