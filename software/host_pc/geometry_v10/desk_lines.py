"""Conditional line likelihood for textured surfaces over a measured desk.

A side can occupy much less than one optical footprint. Fit each sampled
line as a mixture of panels rather than locating a single gradient maximum.
The measured background is retained outside the object. The object radiance
is profiled with correlated texture, so many pixels on the same stripe do
not become independent depth anchors.
"""
from .opaque_desk import (np,cv2,need,unpack,project_jacobian,removed,assemble,smoothness,
                          optimize)
from .profiled_panels import setup as strips

def setup(im,back,p,sc,e,rec,kernel):
    dy=rec["desk"]["shift_y_px"]
    o=strips(im,p,sc,e,dy)
    ids=o["ids"]
    m,k=ids.shape
    x,y=np.rint(o["pts"]+[0.,dy*e]).astype(int).T
    o["background"]=back[y,x].astype(float)
    o["slopes"]=np.stack([cv2.Sobel(back,cv2.CV_32F,1-i,i,ksize=3,scale=.125)[y,x]
                            for i in (0,1)],1).astype(float)
    o["obs"]=o["values"]-o["background"][ids]
    o["prior"]=np.delete(np.delete(o["prior"],-3,0),-3,1)
    o["mean"]=np.delete(o["mean"],-3)
    var,rho=smoothness(im,p,sc,e,dy)
    n=len(o["faces"])
    ij=(np.arange(k)[None,:]-np.arange(k)[:,None])**2
    smooth=var*np.power(rho[1-o["axis"]][:,None,None],ij[None,:,:])
    if kernel=="observed":
        o["K"]=o["K"][:-1]
    else:
        need(kernel=="smooth","kernel")
        o["K"]=np.broadcast_to(smooth,(n,m,k,k))
    o.update(tau=var,rho=rho,sigma=max(2.15,float(rec["reference"][e]["noise"])))
    return o

def lines(o,v,sc,e):
    uv,J=project_jacobian(v[:6],*sc,e)
    hull=cv2.convexHull(uv.astype("f"),clockwise=False,returnPoints=False).ravel()
    m,dm=removed(o["pts"],uv[hull],J[hull],v[6],o["background"],o["slopes"])
    X,d,area=assemble(o,v,sc,e)
    ids=o["ids"]
    n=len(o["faces"])
    k=ids.shape[1]
    X1=X[ids]
    y=o["obs"]+m[ids]
    F=X1[:,:,:n].transpose(2,0,1)
    # K is per face and per detector direction. No cross-face continuation.
    B=o["K"]*F[:,:,None,:]
    C=(B*F[:,:,:,None]).sum(0)+np.eye(k)*o["sigma"]**2
    inv=np.linalg.inv(C)
    M=inv@X1
    gram=X1.transpose(0,2,1)@M
    rhs=np.einsum("bij,bi->bj",M,y)
    prior=o["prior"]
    beta=o["mean"]
    nu=8.
    weights=np.ones(len(y))
    for _ in range(36):
        H=np.einsum("b,bij->ij",weights,gram)+prior
        nxt=np.linalg.solve(H,weights@rhs+prior@o["mean"])
        diff=max(abs(nxt-beta))
        beta=nxt
        err=X1@beta-y
        z=np.einsum("bij,bj->bi",inv,err)
        power=np.einsum("bi,bi->b",z,err)
        weights=(nu+k)/(nu+power)
        if diff<.00002:break
    need(diff<.02,"panel_level_unstable")
    penalty=beta-o["mean"]
    sign,ld=np.linalg.slogdet(C)
    need((sign>0.).all(),"indefinite_texture")
    loss=.5*(ld.sum()+(nu+k)*np.log1p(power/nu).sum()+penalty@prior@penalty)
    W=inv-weights[:,None,None]*z[:,:,None]*z[:,None,:]
    Z=np.einsum("bij,fbij->bif",W,B)
    D=d[ids]
    light=beta[:n]+(o["relative"]@beta[n:])[:,None]
    raw=(np.einsum("ifp,if->ip",d,light)-dm)[ids]
    # The residual covariance contributes to the gradient at every occlusion.
    covariance=np.einsum("bif,bifp->bp",Z,D)
    tilt=np.linalg.solve(H,np.einsum("bik,bip,b->kp",M,raw,weights))
    U=raw-X1@tilt
    H0=np.einsum("bip,biq,b->pq",U,inv@U,weights)+tilt.T@prior@tilt
    var=C.diagonal(axis1=-2,axis2=-1)
    dvar=np.einsum("bif,bifp->bip",B.diagonal(axis1=-2,axis2=-1).transpose(1,2,0),D)/var[:,:,None]
    H0+=2.*np.einsum("bik,bil->kl",dvar,dvar)
    g=np.einsum("bip,bi,b->p",raw,z,weights)+covariance.sum(0)
    score=np.einsum("bip,bi,b->bp",U,z,weights)+covariance
    blocks=np.zeros((o["group"].max()+1,7))
    np.add.at(blocks,o["group"].ravel(),score)
    return dict(loss=float(loss),g=g,H=H0,S=blocks.T@blocks,
       data=dict(beta=beta.tolist(),sigma=float(np.sqrt(o["tau"])),rho=o["rho"].tolist(),
                 lines=len(ids),mad=float(np.median(abs(err))),power=float(np.median(power))))

def solve(images,back,rec,p,obs,kernel="smooth",weight=4.):
    sc=unpack(rec["table"])
    eyes=[setup(im,b,p,sc,e,rec,kernel) for e,(im,b) in enumerate(zip(images,back))]
    return optimize(p,sc,images[0].shape,eyes,obs,weight=weight,evaluate=lines)

