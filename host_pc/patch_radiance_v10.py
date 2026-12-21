"""Joint stereo cuboid fit with correlated foreground and desk radiances.

For a 3x3 tile y, C = readout*I + sum_j diag(a_j) K_j diag(a_j).
a_j is projected coverage of face j or of the exterior. K_j is estimated
exclusively in the same eye, on exposed material. The shape likelihood
includes the log determinant as well as the Mahalanobis term. No dimension,
range, material label or synthetic depth enters the intensity model.
"""
from silhouette_seed_v10 import (np,cv2,geometry,unpack,project_jacobian,need,FAIL)
from mixed_panel_v9 import assemble,sensitivity
from visible_faces_v9 import panels
from relief_pair_v10 import mad

def texture(im,mask,delta,default=None):
    # Local covariance inferred at one and three pixels. Shrink to independent
    # read noise when a face is too small to identify a correlation length.
    if mask.sum()<25:
        if default is not None:return default
        raise ValueError("limited_intensity_samples")
    a=im[mask].astype(float)
    med=float(np.median(a))
    spread=np.clip(max(mad(a),.6*np.std(a)),1.6,52.)
    r=np.clip(im.astype(float)-med,-2.6*spread,2.6*spread)
    variance=max(.25,float(np.mean(r[mask]**2))-3.)
    def corr(k):
        u,t=[],[]
        for d,m in ((r,mask),(r.T,mask.T)):
            valid=m[k:]&m[:-k]
            u.append(d[k:][valid])
            t.append(d[:-k][valid])
        x,y=map(np.concatenate,(u,t))
        return np.clip((x@y)/max(variance*len(x),1.),.02,.98)
    short,long=corr(1),corr(3)
    l2=np.clip(4./max(.12,np.log(short/long)),.45,18.)
    fraction=min(.975,short*np.exp(.5/l2))
    cov=variance*(fraction*np.exp(-.5*delta/l2)+(1.-fraction)*np.eye(len(delta)))
    return med,cov,variance

def prepare(im,q,sc,eye,dy,edge=3):
    uv,faces=panels(q,*sc,eye)
    uv+=np.array([0.,eye*dy])
    need(np.all(uv>=6.) and np.all(uv<np.array(im.shape[::-1])-7.),"clipped_fit")
    x0,y0=np.maximum([0,0],np.floor(uv.min(0)-25).astype(int))
    x1,y1=np.minimum(im.shape[::-1],np.ceil(uv.max(0)+26).astype(int))
    patch=im[y0:y1,x0:x1]
    origin=np.r_[x0,y0]
    def mask(p):
        m=np.zeros_like(patch)
        cv2.fillConvexPoly(m,cv2.convexHull(np.rint((p-origin)*16).astype("i")),1,shift=4)
        return m
    def dist(m):return cv2.distanceTransform(m,cv2.DIST_L2,5)
    K=edge**2
    off=np.indices((edge,edge))[::-1].reshape(2,-1).T
    delta=np.sum((off[:,None]-off[None])**2,axis=2)
    hull=mask(uv)
    outside=dist(1-hull)
    interior=dist(hull)
    table=texture(patch,(outside>=6)&(outside<23),delta)
    body=texture(patch,interior>=min(3.,.45*interior.max()),delta)
    need(abs(body[0]-table[0])>max(8.,.85*np.sqrt(table[2])),"poor_silhouette")
    boundary=(outside<4.2)&(interior<4.2)
    regions=[]
    for poly in faces:
        depth=dist(mask(uv[poly]))
        boundary|=(depth>0.)&(depth<3.5)
        regions.append(texture(patch,depth>=3.5,delta,default=body))
    # Entire tiles are sampled. Stripe subsampling would destroy correlations.
    cols=np.arange(0,patch.shape[1]-edge+1,edge)
    rows=np.arange(0,patch.shape[0]-edge+1,edge)
    u,v=np.meshgrid(cols,rows)
    xy=np.column_stack((u.ravel(),v.ravel()))[:,None,:]+off
    sel=boundary[xy[:,:,1],xy[:,:,0]].any(1)
    inner=interior[xy[:,:,1],xy[:,:,0]].min(1)>3.
    def sparse(mask,n):
        ids=np.flatnonzero(mask)
        return ids[np.linspace(0,len(ids)-1,min(n,len(ids)),dtype=int)]
    picks=np.r_[sparse(sel,250),sparse(inner&~sel,40)]
    need(len(picks)>=8,"short_contour")
    xy=xy[picks].reshape(-1,2)
    Y=patch[xy[:,1],xy[:,0]].astype(float).reshape(-1,K)
    coords=xy+origin
    relative=(coords-uv.mean(0))/np.maximum(np.ptp(uv,axis=0),1.)
    return dict(pts=coords-[0.,dy*eye],faces=faces,values=Y,relative=relative,
                mu=np.array([t[0] for t in regions+[table]]+[0.,0.]),
                K=np.array([t[1] for t in regions+[table]]),contrast=abs(body[0]-table[0]),
                roughness=float(np.sqrt(np.median([r[2] for r in regions]))),
                table_noise=float(np.sqrt(table[2])))

def dot(x,y):
    return np.einsum("...i,...i->...",x,y)

def eye_loss(obs,p,sc,eye):
    X,deriv,body=assemble(obs,p,sc,eye)
    y=obs["values"]
    tiles,k=y.shape
    n=len(obs["faces"])
    f=np.column_stack((X[:,:n],1.-body)).reshape(tiles,k,n+1)
    matrix=np.column_stack((X[:,:n],1.-body,X[:,n:])).reshape(tiles,k,n+3)
    K=obs["K"]
    # C is SPD by construction. No pseudoinverse or discarded eigenmodes.
    fc=f.transpose(2,0,1)
    C=np.sum(fc[:,:,:,None]*K[:,None]*fc[:,:,None,:],axis=0)
    C+=np.eye(k)*3.25
    Cinv=np.linalg.inv(C)
    M=Cinv@matrix
    yy=dot(Cinv,y[:,None,:])
    G=matrix.transpose(0,2,1)@M
    Y=dot(matrix.transpose(0,2,1),yy[:,None,:])
    prior=np.diag(np.r_[np.full(n,1./60**2),1./10**2,1./9**2,1./9**2])
    base=obs["mu"]
    nu=10.
    weights=np.ones(tiles)
    beta=base
    for _ in range(14):
        info=np.einsum("b,bij->ij",weights,G)+prior
        new=np.linalg.solve(info,weights@Y+prior@base)
        move=np.max(abs(new-beta))
        beta=new
        error=matrix@beta-y
        precision=M@beta-yy
        q=dot(error,precision)
        weights=(nu+k)/(nu+q)
        if move<.0005:break
    value=.5*(np.linalg.slogdet(C)[1].sum()+(nu+k)*np.log1p(q/nu).sum()+(beta-base)@prior@(beta-base))
    # Envelope theorem after elimination of the nuisance intensity terms.
    D=deriv.reshape(tiles,k,n,7)
    dA=np.concatenate((D,-D.sum(axis=2,keepdims=True)),axis=2)
    dL=beta[:n]-beta[n]+(obs["relative"]@beta[n+1:])[:,None]
    J=np.einsum("bikj,bik->bij",D,dL.reshape(tiles,k,n))
    U=weights[:,None]*precision
    W=Cinv-U[:,:,None]*precision[:,None,:]
    cscore=np.einsum("bij,fij,bjf->bif",W,K,f)
    texture_grad=np.einsum("bif,bifp->bp",cscore,dA)
    gradient=np.einsum("bij,bi->bj",J,U)+texture_grad
    inv=np.linalg.inv(info)
    Jp=inv@np.einsum("bik,bij->kj",M*weights[:,None,None],J)
    R=J-matrix@Jp
    H=np.einsum("bik,bij->kj",R*weights[:,None,None],Cinv@R)+Jp.T@prior@Jp
    # Diagonal Fisher approximation for variance curvature. The gradient
    # above uses the full covariance including both left/right derivatives.
    V=np.einsum("bif,f,bifp->bip",f,K[:,0,0],dA)/C.diagonal(axis1=1,axis2=2)[:,:,None]
    H+=2.*np.einsum("bik,bij->kj",V,V)
    score=np.einsum("bij,bi->bj",R,U)+texture_grad
    seam=[float(abs(beta[j]-beta[0])/np.sqrt(max(1.e-8,inv[0,0]+inv[j,j]-2.*inv[0,j]))) for j in range(1,n)]
    return dict(value=float(value),grad=gradient.sum(0),info=H,cluster=score.T@score,roughness=obs["roughness"],
                contrast=obs["contrast"],desk_noise=obs["table_noise"],seam=seam,levels=beta[:n+1].tolist(),
                tiles=tiles,profile_change=float(move))


def fit(images,record,steps=21):
    scene=unpack(record["table"])
    seed=np.asarray(record["start"],float)
    z=geometry(seed,scene)[0][2]
    dy=record["desk"]["shift_y_px"]
    need(135.<z<4500. and abs(dy)<.5,"outside_desk_support")
    eyes=[prepare(im,seed,scene,e,dy) for e,im in enumerate(images)]
    def objective(t):
        need(np.isfinite(t).all() and min(t[3:6])>2.5 and scene[1]-t[5]>3. and .42<t[6]<2.25,
             "unsupported_pose")
        data=[eye_loss(o,t,scene,e) for e,o in enumerate(eyes)]
        return sum(v["value"] for v in data),sum(v["grad"] for v in data),sum(v["info"] for v in data),data
    mm=z/scene[-1][0]
    scale=np.r_[mm,mm,mm/max(seed[3:]),mm,mm,mm,.3]
    p=np.r_[seed,1.]
    loss,g,H,s=objective(p)
    initial=[v["value"] for v in s]
    lm=.01
    progress=0
    converged=False
    for i in range(steps):
        G=H*scale[:,None]*scale[None,:]
        damping=lm*np.maximum(np.diag(G),.1)
        delta=-np.linalg.solve(G+np.diag(damping),g*scale)
        magnitude=float(abs(delta).max())
        if magnitude<.0008 and lm<=.5:
            converged=True
            break
        candidate=p+scale*delta/max(1.,magnitude/1.7)
        try:val,u,A,b=objective(candidate)
        except FAIL:
            lm*=5.
            continue
        if not val<loss:
            lm*=5.
            continue
        gain=loss-val
        p,loss,g,H,s=candidate,val,u,A,b
        progress+=1
        if gain<.001 and magnitude<.02 and lm<=.5:
            converged=True
            break
        lm=max(.0001,lm/3.)
    need(progress>0 and np.isfinite(loss),"stalled_fit")
    q=p[:6]
    drift=0.
    for e,o in enumerate(eyes):
        uv,faces=panels(q,*scene,e)
        need(len(faces)==len(o["faces"]) and all(np.array_equal(a,b) for a,b in zip(faces,o["faces"])),
             "visibility_change")
        need(np.all(uv>=4.) and np.all(uv<=np.array(images[e].shape[::-1])-5.),"clipped_refit")
        drift=max(drift,float(np.linalg.norm(uv-project_jacobian(seed,*scene,e)[0],axis=1).max()))
    need(drift<9.,"excessive_drift")
    names=("roughness","contrast","desk_noise","seam","levels","tiles","profile_change")
    return q,dict(blur=float(p[6]),steps=i+1,updates=progress,converged=converged,drift=drift,
                  gains=[a-b["value"] for a,b in zip(initial,s)],
                  sensitivity=sensitivity(s,q),eyes=[{n:e[n] for n in names} for e in s])

