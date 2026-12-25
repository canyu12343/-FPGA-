"""Long scan-line likelihood for a physical, opaque, multi-face box.

The same camera observes an exterior desk and multiple projected faces.
Separate unknown radiances are eliminated over all lines in that eye.
Texture correlation is measured independently on the two readout axes.
A central section sees both surfaces even when a narrow side is thinner
than the PSF. No known size, target position, orientation or range is used.
"""
from silhouette_seed_v10 import geometry,project_jacobian,unpack,need,FAIL,np,cv2
from visible_faces_v9 import panels
from mixed_panel_v9 import assemble,sensitivity
from rigid_stereo_fit_v9 import observations,constraint
from outline_statistics_v9 import _texture
from face_bundle_v10 import evidence

MODEL="radiometric_lines_v1"

def strips(uv,faces,size=9,include=True):
    segments={}
    for face in faces:
        for x,y in zip(face,np.roll(face,-1)):
            key=tuple(sorted((x,y)))
            segments[key]=segments.get(key,0)+1
    out=[]
    for j,((i,k),count) in enumerate(segments.items()):
        if not include and count>1:continue
        v=uv[k]-uv[i]
        hi=int(abs(v[1])>abs(v[0]))
        lo=1-hi
        t=v[hi]
        if abs(t)<3.:continue
        x,y=sorted([uv[i,hi],uv[k,hi]])
        index=np.arange(np.ceil(x+.5),np.ceil(y-.5))
        jump=max(1,int(np.ceil(len(index)/50)))
        index=index[jump//2::jump]
        if not len(index):continue
        points=uv[i]+((index-uv[i,hi])/t)[:,None]*v
        xy=np.repeat(np.rint(points).astype(int)[:,None,:],size,axis=1)
        xy[:,:,lo]+=np.arange(size)-size//2
        for a,b in enumerate(xy):out.append((b,hi,j*256+a//6,count==2))
    need(len(out)>=20,"insufficient_profile")
    coords,axis,group,seam=map(np.asarray,zip(*out))
    return coords,axis,np.unique(group,return_inverse=True)[1],seam

def setup(im,p,sc,eye,dy,include=True):
    uv,faces=panels(p,*sc,eye)
    uv+=[0.,dy*eye]
    need(np.all(uv>=6.) and np.all(uv<np.array(im.shape[::-1])-7.),"clipped")
    xy,axis,group,seam=strips(uv,faces,include=include)
    pts,ids=np.unique(xy.reshape(-1,2),axis=0,return_inverse=True)
    need((pts>=0).all() and (pts<np.array(im.shape[::-1])).all(),"offscreen")
    size=xy.shape[1]
    lo=np.maximum(0,np.floor(uv.min(0)-26.).astype(int))
    hi=np.minimum(im.shape[::-1],np.ceil(uv.max(0)+27.).astype(int))
    tile=im[lo[1]:hi[1],lo[0]:hi[0]]
    def support(u):
        mask=np.zeros_like(tile)
        path=cv2.convexHull(np.rint((u-lo)*16).astype("i"))
        cv2.fillConvexPoly(mask,path,1,shift=4)
        return cv2.distanceTransform(mask,cv2.DIST_L2,5),cv2.distanceTransform(1-mask,cv2.DIST_L2,5)
    center,ring=support(uv)
    sub=[support(uv[f])[0] for f in faces]
    def stats(mask):
        return [_texture(tile,mask,i,size) for i in (0,1)]
    ground=stats((ring>=6.)&(ring<=24.))
    base=stats(center>=min(4.,center.max()*.5))
    intensity=base[0][0]-ground[0][0]
    need(abs(intensity)>7.,"low_contrast")
    colors=[]
    for d in sub:
        core=d>min(4.,d.max()*.55)
        pure=core.sum()>=40 and d.max()>=5.
        colors.append(stats(core) if pure else base)
    colors.append(ground)
    K=np.array([[q[1] for q in a] for a in colors])
    eye_cov=K[:,axis]
    values=im[xy[:,:,1],xy[:,:,0]].astype(float)
    return dict(pts=pts-[0.,dy*eye],faces=faces,relative=(pts-uv.mean(0))/np.maximum(1.,np.ptp(uv,axis=0)),
                ids=ids.reshape(xy.shape[:2]),axis=axis,seam=seam,group=group,values=values,
                mean=np.r_[[q[0][0] for q in colors],0.,0.],K=eye_cov,contrast=float(intensity),
                prior=np.diag(np.r_[np.full(len(faces),1./35**2),1./8**2,1./7**2,1./7**2]))

def eye_term(o,p,sc,e):
    X,D,body=assemble(o,p,sc,e)
    n=len(o["faces"])
    idx=o["ids"]
    A=np.column_stack((X[:,:n],1.-body,X[:,n:]))[idx]
    shares=A[:,:,:n+1]
    y=o["values"]
    k=y.shape[1]
    F=shares.transpose(2,0,1)
    B=o["K"]*F[:,:,None,:]
    C=(B*F[:,:,:,None]).sum(0)+np.eye(k)*2.5
    inv=np.linalg.inv(C)
    M=inv@A
    gram=A.transpose(0,2,1)@M
    rhs=np.einsum("bik,bi->bk",M,y)
    weights=np.ones(len(y))
    prior=o["prior"]
    nu=7.
    beta=o["mean"]
    for step in range(24):
        H=np.einsum("b,bij->ij",weights,gram)+prior
        next_beta=np.linalg.solve(H,weights@rhs+prior@o["mean"])
        change=max(abs(next_beta-beta))
        beta=next_beta
        err=A@beta-y
        z=np.einsum("bij,bj->bi",inv,err)
        power=np.einsum("bi,bi->b",z,err)
        weights=(nu+k)/(nu+power)
        if change<.0001:break
    need(change<.04,"brightness_unstable")
    penalty=beta-o["mean"]
    logdet=np.linalg.slogdet(C)
    need(min(logdet[0])>0.,"covariance")
    value=.5*(logdet[1].sum()+(nu+k)*np.log1p(power/nu).sum()+penalty@prior@penalty)
    # d log L / d a includes the derivative of the spatial covariance.
    W=inv-weights[:,None,None]*z[:,:,None]*z[:,None,:]
    Z=np.einsum("bij,fbij->bif",W,B)
    dA=np.concatenate([D,-D.sum(1,keepdims=True)],1)[idx]
    L=beta[:n]-beta[n]+(o["relative"]@beta[n+1:])[:,None]
    J=np.einsum("ifp,if->ip",D,L)[idx]
    # Eliminate brightness in the Gauss-Newton system before coupling eyes.
    step=np.linalg.solve(H,np.einsum("bik,bip,b->kp",M,J,weights))
    U=J-A@step
    info=np.einsum("bip,biq,b->pq",U,inv@U,weights)+step.T@prior@step
    diag=C.diagonal(axis1=-2,axis2=-1)
    dvar=np.einsum("bif,bifp->bip",B.diagonal(axis1=-2,axis2=-1).transpose(1,2,0),dA)/diag[:,:,None]
    info+=2.*np.einsum("bik,bil->kl",dvar,dvar)
    texture=np.einsum("bif,bifp->bp",Z,dA)
    scores=np.einsum("bip,bi,b->bp",J,z,weights)+texture
    tilted=np.einsum("bip,bi,b->bp",U,z,weights)+texture
    block=np.zeros((o["group"].max()+1,7))
    np.add.at(block,o["group"],tilted)
    return dict(value=float(value),grad=scores.sum(0),info=info,cluster=block.T@block,
                levels=beta[:n+1].tolist(),noise=float(np.median(abs(err))),lines=len(y),
                seams=int(o["seam"].sum()),change=float(change),contrast=o["contrast"])

def solve(images,record,p0,obs,blur=1.,include=True):
    sc=unpack(record["table"])
    z=geometry(p0,sc)[0][2]
    mm=z/sc[-1][0]
    scale=mm*np.array([1.,1.,1./max(p0[3:]),1.,1.,1.,.25/mm])
    eyes=[setup(im,p0,sc,e,record["desk"]["shift_y_px"],include) for e,im in enumerate(images)]
    need(eyes[0]["contrast"]*eyes[1]["contrast"]>0.,"opposite_polarity")
    def objective(p):
        need(min(p[3:6])>2.5 and sc[1]>p[5]+3. and np.isfinite(p).all() and .43<p[6]<2.,"bad_shape")
        data=[eye_term(o,p,sc,e) for e,o in enumerate(eyes)]
        for i in data:
            for key in ("value","grad","info"):i[key]/=3.
            i["cluster"]/=9.
        for m in obs:
            r,j=constraint(p[:6],sc,m)
            w=1./np.hypot(1.,r/2.5)
            data.append(dict(value=6.25*(1./w-1.),grad=w*r*j,info=w*np.outer(j,j),
                          cluster=max(w,(w*r)**2)*np.outer(j,j)))
        return sum(d["value"] for d in data),sum(d["grad"] for d in data),sum(d["info"] for d in data),data
    v=np.r_[p0,blur]
    val,g,H,terms=objective(v)
    initial=[d["value"] for d in terms]
    lm=.01
    done=False
    gains=0
    for i in range(26):
        hs=H*scale[:,None]*scale
        step=-np.linalg.solve(hs+np.diag(lm*np.maximum(np.diag(hs),.05)),scale*g)
        mag=max(abs(step))
        if mag<.001 and lm<=.5:
            done=True
            break
        fit=v+scale*step/max(1.,mag/1.25)
        try:loss,u,h,extra=objective(fit)
        except FAIL:
            lm*=5.
            continue
        if loss>=val:
            lm*=5.
            if lm>100:break
            continue
        gains+=1
        gain=val-loss
        v,val,g,H,terms=fit,loss,u,h,extra
        if lm<.5 and mag<.02 and gain<.001:
            done=True
            break
        lm=max(.0001,lm/3.)
    p=v[:6]
    drift=0.
    for e,o in enumerate(eyes):
        uv,faces=panels(p,*sc,e)
        need(len(faces)==len(o["faces"]) and all(np.array_equal(x,y) for x,y in zip(faces,o["faces"])),
             "visibility_changed")
        origin=project_jacobian(p0,*sc,e)[0]
        drift=max(drift,float(np.max(np.linalg.norm(uv-origin,axis=1))))
        need((uv>=4.).all() and (uv<np.array(images[0].shape[::-1])-5.).all(),"clipped")
    need(drift<7. and gains>0,"unbounded_fit")
    information={n:[v[n] for v in terms[:2]] for n in ("levels","lines","seams","noise","change","contrast")}
    return p,dict(information,steps=i+1,moved=drift,converged=done,accepted=gains,blur=float(v[6]),
                  gains=[float(initial[i]-terms[i]["value"]) for i in range(2)],
                  residuals=[constraint(p,sc,a)[0] for a in obs],sensitivity=sensitivity(terms,p))

def refine(arr,record,result,include=True):
    start=next(k for k in ("border","entry") if "q" in result.get(k,{}))
    p=np.array(result[start]["q"],float)
    init=float(result[start]["stats"].get("blur",1.))
    sc=unpack(record["table"])
    try:
        obs,bad=observations(arr[:2],arr[2],arr[3],sc,p,record["sigma"],record["desk"])
    except FAIL as exc:
        obs,bad=[],str(exc)
    try:
        v,diag=solve(arr[:2],record,p,obs,init,include)
        out=dict(q=v.tolist(),stats=diag,start=start,obs=obs,bad=bad)
        try:out["proof"]=evidence(arr[:2],arr[2],arr[3],record,v)
        except FAIL as exc:out["proof_error"]=str(exc) or type(exc).__name__
        return out
    except FAIL as exc:return dict(start=start,reason=str(exc) or type(exc).__name__)
