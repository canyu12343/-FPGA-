"""Composite radiometry on a fixed support with known background observations.

The unexplained variation *on* a textured face is much greater than on a
registered empty table. The variance of a mixture changes with coverage, too.
Use both absolute radiance and local changes. Profile the face levels for
each direction of each trial. The two eyes share only pose and optical width.
"""
from .empty_fit import (np,cv2,project_jacobian,need,FAIL,panels,unpack,geometry,
                      sampling,assemble,removed,observations,constraint)
from plane_model_v7 import mad

def smoothness(im,p,sc,e,dy):
    uv,faces=panels(p,*sc,e)
    uv+=np.array([0.,e*dy])
    lower=np.floor(uv.min(0)-2.).astype(int)
    upper=np.ceil(uv.max(0)+3.).astype(int)
    tile=im[lower[1]:upper[1],lower[0]:upper[0]].astype(float)
    parts=[]
    differences=[[],[]]
    for f in faces:
        mask=np.zeros(tile.shape,np.uint8)
        cv2.fillConvexPoly(mask,np.rint((uv[f]-lower)*16).astype("i"),1,shift=4)
        dt=cv2.distanceTransform(mask,cv2.DIST_L2,5)
        inside=dt>3.
        if inside.sum()<24:continue
        data=tile[inside]
        parts.append(data-np.median(data))
        for j in (0,1):
            pairs=inside&np.roll(inside,1,axis=j)
            differences[j].append((tile-np.roll(tile,1,axis=j))[pairs])
    if not parts:return 9.,np.array([.7,.7])
    v=np.clip(mad(np.concatenate(parts)),2.,27.)**2
    variance=max(0.,v-4.)
    # Low-texture images do not need a spatial texture prior.
    rho=np.zeros(2)
    if variance>1.:
        for j,s in enumerate(differences):
            data=np.concatenate(s)
            if len(data)<24:continue
            rho[1-j]=np.clip(1.-max(0.,.5*mad(data)**2-4.)/variance,0.,.97)
    return float(variance),rho

def setup(im,back,p,sc,e,rec,order=1):
    dy=rec["desk"]["shift_y_px"]
    o=sampling(im,back,p,sc,e,rec,order)
    pts=np.rint(o["pts"]+[0.,dy*e]).astype(int)
    w=im.shape[1]
    ids=pts[:,1]*w+pts[:,0]
    table={k:i for i,k in enumerate(ids)}
    ii,jj,axis=map(np.asarray,zip(*[(i,table[k+v],j) for i,k in enumerate(ids)
                                  for j,v in enumerate((1,w)) if k+v in table]))
    tau,rho=smoothness(im,p,sc,e,dy)
    s=max(2.15,rec["reference"][e]["noise"])
    # Each pair shares two photosites with the intensity term. Temper the
    # composite likelihood and strengthen independent Q6-supported anchors.
    count=len(pts)
    idx=np.arange(count)
    a=np.r_[idx,ii]
    b=np.r_[idx,jj]
    sign=np.r_[np.zeros(count),-np.ones(len(ii))]
    o.update(tau=tau,rho=rho,sd=s,idx=(a,b,sign),across=np.r_[np.zeros(count),rho[axis]],
             pairs=len(ii),blocks=o["blocks"].ravel())
    return o

def photon_stats(o,X,d):
    n=len(o["faces"])
    a,b,t=o["idx"]
    A=X[:,:n]
    r=o["across"]
    V=np.einsum("ij,ij->i",A,A)
    U=V[a]-t*V[b]-2.*r*np.einsum("ij,ij->i",A[a],A[b])
    variance=(1.-t)*o["sd"]**2+o["tau"]*U
    need(np.min(variance)>0.,"invalid_variance")
    # d log V. The covariance term is present only across a shared facet.
    D=np.einsum("ij,ijk->ik",A,d)
    mixed=np.einsum("ij,ijk->ik",A[a],d[b])+np.einsum("ij,ijk->ik",A[b],d[a])
    dl=2.*(D[a]-t[:,None]*D[b]-r[:,None]*mixed)*(o["tau"]/variance)[:,None]
    return variance,dl

def levels(A,y,V,o):
    nu=5.
    prior=o["prior"]
    mean=o["level"]
    w=1./V
    beta=mean
    for i in range(42):
        F=A.T*w
        new=np.linalg.solve(F@A+prior,F@y+prior@mean)
        diff=np.max(abs(new-beta))
        beta=new
        r=A@beta-y
        w=(1.+nu)/(nu*V+r*r)
        if diff<.00008:break
    need(diff<.03,"unresolved_levels")
    change=beta-mean
    dev=.5*((np.log(V)+(1.+nu)*np.log1p(r*r/(nu*V))).sum()+change@prior@change)
    return beta,float(dev),w,r

def eye_term(o,v,sc,e):
    uv,J=project_jacobian(v[:6],*sc,e)
    X,d,A=assemble(o,v,sc,e)
    n=len(o["faces"])
    hull=cv2.convexHull(uv.astype("f"),clockwise=False,returnPoints=False).ravel()
    if o["order"]:
        m,K=removed(o["pts"],uv[hull],J[hull],v[6],o["back"],o["slopes"])
    else:
        m=A*o["back"]
        K=d.sum(1)*o["back"][:,None]
    a,b,t=o["idx"]
    Y=o["y"]+m
    V,C=photon_stats(o,X,d)
    P=X[a]+t[:,None]*X[b]
    beta,loss,w,r=levels(P,Y[a]+t*Y[b],V,o)
    illumination=beta[:n]+(o["relative"]@beta[n:])[:,None]
    L=np.einsum("ij,ijk->ik",illumination,d)-K
    R=L[a]+t[:,None]*L[b]
    U=P.T*w
    corr=np.linalg.solve(U@P+o["prior"],U@R)
    A=R-P@corr
    H=(R.T*w)@A+.5*C.T@C
    g=R.T@(w*r)+C.T@(.5*(1.-w*r*r))
    scores=A*(w*r)[:,None]+.5*C*(1.-w*r*r)[:,None]
    block=np.zeros((o["block_count"],7))
    np.add.at(block,o["blocks"][a],scores)
    return dict(loss=loss,g=g,H=H,S=block.T@block,
         data=dict(beta=beta.tolist(),sigma=float(np.sqrt(o["tau"])),rho=o["rho"].tolist(),
                  mad=float(np.median(np.abs(r[:len(o["pts"])]))),pixels=len(X),pairs=o["pairs"]))

def optimize(p0,sc,shape,eyes,obs,spread=.94,weight=12.,evaluate=eye_term):
    """Scale-aware LM with strict visibility and displacement checks."""
    start=[project_jacobian(p0,*sc,i)[0] for i in range(2)]
    mm=geometry(p0,sc)[0][2]/sc[-1][0]
    scale=np.r_[mm*np.array([1.,1.,1./max(p0[3:]),1.,1.,1.]),.23]
    def terms(v):
        need(np.isfinite(v).all() and min(v[3:6])>2.5 and v[5]<sc[1]-3. and .38<v[6]<1.95,
             "bad_extent")
        data=[]
        motion=0.
        for e,o in enumerate(eyes):
            uv,f=panels(v[:6],*sc,e)
            need(len(f)==len(o["faces"]) and all(np.array_equal(u,h) for u,h in zip(f,o["faces"])),
                 "changed_visibility")
            need((uv>=4.).all() and (uv<np.array(shape[::-1])-5.).all(),"clipped")
            motion=max(motion,float(np.linalg.norm(uv-start[e],axis=1).max()))
            need(motion<7.,"unbounded_motion")
            data.append(evaluate(o,v,sc,e))
        loss,g,H,S=[sum(u[k] for u in data)/(weight**2 if k=="S" else weight) for k in ("loss","g","H","S")]
        for m in obs:
            r,j=constraint(v[:6],sc,m)
            w=1./np.hypot(1.,r/3.)
            loss+=9.*(1./w-1.)
            g+=w*r*j
            H+=w*np.outer(j,j)
            S+=max(w,(w*r)**2)*np.outer(j,j)
        return loss,g,H,S,data,motion
    v=np.r_[p0,spread]
    val,g,H,S,data,move=terms(v)
    initial=[t["loss"] for t in data]
    lm=.01
    done=False
    gains=0
    for i in range(32):
        M=H*scale*scale[:,None]
        step=-np.linalg.solve(M+np.diag(lm*np.maximum(.05,np.diag(M))),scale*g)
        norm=max(abs(step))
        if norm<.001 and lm<.5:
            done=True
            break
        trial=v+scale*step/max(1.,norm/1.25)
        try:candidate=terms(trial)
        except FAIL:candidate=None
        if candidate is None or candidate[0]>=val:
            lm*=5.
            if lm>100:break
            continue
        step_cost=val-candidate[0]
        gains+=1
        v=trial
        val,g,H,S,data,move=candidate
        if lm<.5 and norm<.02 and step_cost<.001:
            done=True
            break
        lm=max(.0001,lm/3.)
    need(gains>0 or done,"fit_not_improved")
    inv=np.linalg.inv(H)
    sd=np.sqrt(np.maximum(0.,np.maximum(np.diag(inv),np.diag(inv@S@inv))))
    need(np.isfinite(sd).all(),"ill_conditioned")
    return v[:6],dict(steps=i+1,converged=done,accepted=gains,movement_px=move,loss=float(val),
        blur=float(v[6]),uncertainty=sd.tolist(),gain=[float(a-t["loss"]) for a,t in zip(initial,data)],
        eyes=[t["data"] for t in data],residuals=[constraint(v[:6],sc,m)[0] for m in obs])

def solve(images,back,rec,p,obs,weight=12.,order=1):
    sc=unpack(rec["table"])
    eyes=[setup(im,b,p,sc,e,rec,order) for e,(im,b) in enumerate(zip(images,back))]
    return optimize(p,sc,images[0].shape,eyes,obs,weight=weight)

