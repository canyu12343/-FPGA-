"""Stereo projected areas with local nuisance radiance on the desk.

One brightness per exterior patch is profiled out before the pose solve.
This allows a mottled table without treating a texture gradient as an edge.
Only measured face radiance, desk radiance and PSF are regularised. The
normal equations use a diagonal Schur complement for all desk patches.
The two-eye covariance still excludes systematic calibration errors.
"""
from silhouette_seed_v10 import np,need,unpack,project_jacobian,geometry,FAIL
from mixed_panel_v9 import design,assemble,sensitivity
from visible_faces_v9 import panels


def profile(obs,X,A,background=True):
    """Solve a small dense photometry system and many independent desk terms."""
    m=len(obs["faces"])
    k=obs["blocks"]
    count=obs["block_count"]
    y=obs["values"]
    beta0=np.r_[np.full(m,obs["body"]-obs["base"]),0.,0.]
    prior=np.diag(np.r_[np.full(m,1./72**2),np.full(2,1./12**2)])
    # Background variance is split into a slowly changing local term and a
    # pixel term. Perfectly flat tiles have negligible extra degrees of freedom.
    bg=float(obs["background"])
    broad=(.78*bg if background else 1.e-6)
    prior_bg=1./broad**2
    fine=max(2.,np.sqrt(bg**2-broad**2))
    C=1.-A
    photosigma=obs["photosigma"]
    var=1.65**2+(photosigma*A)**2+(fine*C)**2
    def group(z):return np.bincount(k,z,minlength=count)
    def matrix(z):return np.column_stack([group(u) for u in z.T])
    w=1./var
    beta=beta0
    desk=np.zeros(count)
    nu=5.
    for iteration in range(10):
        W=X.T*w
        B=matrix((w*C)[:,None]*X)
        d=group(w*C*C)+prior_bg
        t=group(w*C*y)/d
        L=W@X+prior-B.T@(B/d[:,None])
        update=np.linalg.solve(L,W@y+prior@beta0-B.T@t)
        local=t-(B@update)/d
        move=max(np.max(abs(update-beta)),np.max(abs(local-desk)))
        beta,desk=update,local
        err=X@beta+C*desk[k]-y
        w=(nu+1.)/(nu*var+err**2)
        if move<.005:break
    # The pixel Jacobian is evaluated at the profiled radiances. Motion
    # changes the bright face fraction and the remaining desk fraction.
    def eliminate(J):
        Jbg=matrix((w*C)[:,None]*J)
        inv=np.linalg.inv(L)
        Q=inv@(W@J-B.T@(Jbg/d[:,None]))
        U=(Jbg-B@Q)/d[:,None]
        R=J-X@Q-C[:,None]*U[k]
        I=(R.T*w)@R+Q.T@prior@Q+prior_bg*(U.T@U)
        return R,I,inv
    value=.5*((beta-beta0)@prior@(beta-beta0)+prior_bg*(desk@desk)+
              np.sum(np.log(var)+(nu+1.)*np.log1p(err**2/(nu*var))))
    return beta,desk[k],w,err,var,value,eliminate,photosigma**2*A-fine**2*C


def eye_fit(obs,par,scene,eye,background=True):
    X,dX,A=assemble(obs,par,scene,eye)
    m=len(obs["faces"])
    beta,bg,w,res,var,value,reduce,vgrad=profile(obs,X,A,background)
    shade=beta[:m][None,:]+(obs["relative"]@beta[m:]-bg)[:,None]
    J=np.einsum("im,imj->ij",shade,dX)
    tangent,I,inv=reduce(J)
    # Variance of the mixture depends on the coverage. Omitting this term
    # would let high-variance desk pixels swallow a uniform white surface.
    V=(vgrad/var)[:,None]*dX.sum(1)
    residual=(w*res)[:,None]
    factor=(1.-w*res**2)[:,None]
    score=residual*J+factor*V
    profile_score=residual*tangent+factor*V
    I+=2.*V.T@V
    tile=np.zeros((obs["block_count"],len(par)))
    np.add.at(tile,obs["blocks"],profile_score)
    seps=[]
    for i in range(1,m):
        diff=abs(beta[i]-beta[0])
        seps.append(float(diff/np.sqrt(max(1.e-8,inv[0,0]+inv[i,i]-2.*inv[0,i]))))
    return dict(value=float(value),grad=score.sum(0),info=I,cluster=tile.T@tile,
                areas=X[:,:m].sum(0).tolist(),seam=seps,radiance=(beta[:m]+obs["base"]).tolist(),
                roughness=float(obs["photosigma"]),contrast=float(abs(obs["body"]-obs["base"])),
                texture=float(np.sqrt(np.mean(bg**2))))


def fit(images,record,pose=None,background=True,steps=22):
    sc=unpack(record["table"])
    initial=np.array(pose if pose is not None else record["start"],float)
    dy=record["desk"]["shift_y_px"]
    f=sc[-1][0]
    z=geometry(initial,sc)[0][2]
    need(135.<z<4500. and abs(dy)<.5,"outside_support")
    obs=[design(im,initial,sc,e,dy) for e,im in enumerate(images)]
    def compute(pt):
        need(np.all(np.isfinite(pt)) and min(pt[3:6])>2.5 and sc[1]-pt[5]>3 and .42<pt[6]<2.25,
             "unresolved_span")
        fits=[eye_fit(o,pt,sc,e,background) for e,o in enumerate(obs)]
        return sum(u["value"] for u in fits),sum(u["grad"] for u in fits),sum(u["info"] for u in fits),fits
    init=np.r_[initial,1.]
    v=init.copy()
    loss,g,H,terms=compute(v)
    norm=z/f
    scale=np.r_[norm,norm,norm/max(initial[3:]),norm,norm,norm,.25]
    costs=[a["value"] for a in terms]
    damping=.015
    converged=False
    progress=0
    for i in range(steps):
        A=H*scale[:,None]*scale
        delta=-np.linalg.solve(A+damping*np.diag(np.maximum(A.diagonal(),.1)),g*scale)
        length=float(np.max(abs(delta)))
        if length<.0005 and damping<.35:
            converged=True
            break
        v0=v+scale*delta/max(1.,length/1.6)
        try:new,h,B,trial=compute(v0)
        except FAIL:
            damping*=5.
            continue
        if new>=loss:
            damping*=5.
            continue
        diff=loss-new
        v,loss,g,H,terms=v0,new,h,B,trial
        progress+=1
        if diff<.0005 and damping<.35 and length<.025:
            converged=True
            break
        damping=max(.0001,damping/3.)
    need(progress>=1 and np.all(np.isfinite(v)),"failed_refit")
    q=v[:6]
    shift=0.
    for e,ob in enumerate(obs):
        uv,faces=panels(q,*sc,e)
        need(len(faces)==len(ob["faces"]) and all(np.array_equal(a,b) for a,b in zip(faces,ob["faces"])),
             "different_visible_faces")
        need(np.all(uv>=4.) and np.all(uv<=np.array(images[e].shape[::-1])-5.),"clipped_refit")
        shift=max(shift,float(np.linalg.norm(uv-project_jacobian(initial,*sc,e)[0],axis=1).max()))
    need(shift<9.,"excessive_drift")
    details=tuple({k:a[k] for k in ("radiance","areas","roughness","texture","seam","contrast")} for a in terms)
    return q,dict(steps=i+1,updates=progress,blur=float(v[6]),converged=converged,drift=shift,
                  eyes=details,gains=[float(b-a["value"]) for b,a in zip(costs,terms)],
                  sensitivity=sensitivity(terms,q))
