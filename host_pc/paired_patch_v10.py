"""Joint binocular radiance likelihood for a six-coordinate rigid hypothesis.

For each visible material the two images see one texture, with Gaussian
covariance in the middle camera. Independent read and modelling noise remain.
Projected coverage is integrated at integer pixel centers. No optical term
changes a Q6 sample or outputs a dense field.
"""
from patch_radiance_v10 import (np,prepare,unpack,assemble,FAIL,need,geometry,
                                 panels,project_jacobian,sensitivity)
from rigid_stereo_fit_v9 import plane
from silhouette_v71 import rot

def face_id(idx):
    if np.all(idx%2):return 2
    return 0 if np.all((idx&4)==(idx[0]&4)) else 1

def plane_map(p,sc,code):
    if code==-1:
        n,b,A,c=sc
        return -n*c[0]*c[4]/b,np.zeros((3,6))
    return plane(p,sc,code)

def shape_ok(ob,uv,faces):
    return (len(faces)==len(ob["faces"]) and
            all(np.array_equal(x,y) for x,y in zip(ob["faces"],faces)))

def middle(xyz,p,sc,axis):
    """Left and right integer pixel rays intersected with one physical plane.

    Right ray r_R sees horizontal shift t=(r_R*v+d_cx)/(1-v_x/f_x).
    Left and right mid-baseline coordinates are u_L-d_L/2 and u_R+t/2.
    """
    v,J=plane_map(p,sc,axis)
    fx,fy,cx,cy,B,dc=sc[-1]
    denom=1.-v[0]/fx
    need(.40<denom<2.5,"near_tangent")
    rays=xyz["rays"]
    t=rays@v+dc
    j=rays@J
    t[:,9:]/=denom
    j[:,9:]=(j[:,9:]+(t[:,9:]/fx)[:,:,None]*J[0])/denom
    sign=xyz["sign"]
    x=xyz["x"]+t*sign
    return x,j*sign[:,:,None]

def set_up(images,s,p,nmax=170):
    sc=unpack(s["table"])
    dy=s["desk"]["shift_y_px"]
    fx,fy,cx,cy,B,dc=sc[-1]
    reference=geometry(p,sc)[0]
    dz=fx*B/reference[2]+dc
    obs=[prepare(im,p,sc,e,dy) for e,im in enumerate(images)]
    need(all(np.array_equal(a,b) for a,b in zip(obs[0]["faces"],obs[1]["faces"]))
          and len(obs[0]["faces"])==len(obs[1]["faces"]),"unpaired_panels")
    codes=[face_id(idx) for idx in obs[0]["faces"]]+[-1]
    n=len(codes)
    sites=obs[0]["pts"].astype(int).reshape(-1,9,2)
    nb=len(sites)
    center=(sites[:,4]-[cx,cy])/[fx,fy]
    rays=np.column_stack((center,np.ones(nb)))
    # Choose the closest entering plane for the sampling center. Outside the
    # box, use the table shift. The sample sets remain fixed during fitting.
    X,_,a=assemble(obs[0],np.r_[p,1.],sc,0)
    mix=np.column_stack((X[:,:n-1],1.-a)).reshape(nb,9,n).mean(axis=1)
    shifts=[]
    for k in codes:
        try:
            v,_=plane_map(p,sc,k)
            d=np.clip(rays@v+dc,dz-5.,dz+5.)
        except FAIL:d=np.full(nb,dz)
        shifts.append(d)
    h,w=images[0].shape
    displacement=np.rint(np.einsum("ij,ji->i",mix,np.array(shifts))).astype(int)
    yoff=int(round(dy))
    valid=(sites[:,0,0]>displacement+1)&(sites[:,0,1]+yoff>=1)&(sites[:,-1,0]-displacement<w-1)&(sites[:,-1,1]+yoff<h-1)
    ids=np.flatnonzero(valid)
    ids=ids[np.linspace(0,len(ids)-1,min(nmax,len(ids)),dtype=int)]
    need(len(ids)>=10,"not_enough_stereo_tiles")
    left=sites[ids]
    right=left.copy()
    right[:,:,0]-=displacement[ids,None]
    right[:,:,1]+=yoff
    y=[]
    for e,uv in enumerate((left,right)):
        t=obs[e]
        poly=project_jacobian(p,*sc,e)[0]
        t["pts"]=uv.reshape(-1,2)-[0.,e*dy]
        t["relative"]=(t["pts"]-poly.mean(0))/np.maximum(np.ptp(poly,axis=0),1.)
        y.append(images[e][uv[:,:,1],uv[:,:,0]].astype(float))
    xy=np.concatenate([o["pts"].reshape(-1,9,2) for o in obs],axis=1)
    x,ycoord=xy[:,:,0],xy[:,:,1]
    rays=np.stack(((x-cx)/fx,(ycoord-cy)/fy,np.ones_like(x)),axis=-1)
    xyz=dict(x=x,rays=rays,sign=np.r_[np.full(9,-.5),np.full(9,.5)][None,:])
    dy2=(ycoord[:,:,None]-ycoord[:,None,:])**2
    Ks=np.array([o["K"] for o in obs])
    var=Ks[:,:,0,0]
    cov1=np.maximum(1.e-5,Ks[:,:,0,1])
    cov2=np.maximum(1.e-6,Ks[:,:,0,2])
    ortho=np.sqrt(np.prod(cov1/var,axis=0))
    ell=np.clip(1.5/np.maximum(.04,np.log(cov1/cov2).mean(0)),.7,15.)
    corr=np.minimum(.98,ortho*np.exp(.5/ell))
    fields=[]
    for i,code in enumerate(codes):
        std=np.sqrt(np.repeat(var[:,i],9))
        fraction=float(corr[i])
        independent=np.diag(std**2*(1.-fraction))
        share=np.full((18,18),1.)
        try:middle(xyz,p,sc,code)
        except FAIL:
            if code in (2,-1):raise
            share[:9,9:]=share[9:,:9]=0.
            code=None
        else:
            # A binocular pair is correlated but sampled by two independent
            # optical paths, especially near a partial occlusion.
            share[:9,9:]=share[9:,:9]=.95 if code==-1 else .91
        fields.append((code,float(ell[i]),np.outer(std,std)*fraction*share,independent))
    brightness=np.concatenate([v["mu"] for v in obs])
    prior=np.diag(np.tile(np.r_[np.full(n-1,1./60**2),1./10**2,1./9**2,1./9**2],2))
    return dict(eyes=obs,scene=sc,fields=fields,xyz=xyz,dy2=dy2,y=np.column_stack(y),
                brightness=brightness,prior=prior)

def system(t,model):
    a,d,part=[],[],[]
    n=len(model["fields"])
    sc=model["scene"]
    N=len(model["y"])
    M=np.zeros((N,18,2*(n+2)))
    for eye,o in enumerate(model["eyes"]):
        X,D,area=assemble(o,t,sc,eye)
        A=np.column_stack((X[:,:n-1],1.-area))
        a.append(A.reshape(N,9,n))
        d.append(np.concatenate((D,-D.sum(1,keepdims=True)),1).reshape(N,9,n,7))
        b=eye*(n+2)
        M[:,eye*9:(eye+1)*9,b:b+n+2]=np.column_stack((A,X[:,n-1:])).reshape(N,9,n+2)
    a=np.concatenate(a,axis=1)
    d=np.concatenate(d,axis=1)
    C=np.tile(3.25*np.eye(18),(N,1,1))
    # dC/dt is a sum of a left factor variation and its transpose.
    L=np.zeros((N,18,18,7))
    for i,(code,ell,corr,indep) in enumerate(model["fields"]):
        if code is None:x=model["xyz"]["x"]
        else:x,j=middle(model["xyz"],t[:6],sc,code)
        delta=x[:,:,None]-x[:,None,:]
        K=corr*np.exp(-.5*(delta**2+model["dy2"])/ell)
        r=(K+indep)*a[:,None,:,i]
        C+=r*a[:,:,i,None]
        L+=r[:,:,:,None]*d[:,:,i,None,:]
        if code is not None and code!=-1:
            V=-delta*K*a[:,:,i,None]*a[:,None,:,i]/ell
            L[:,:,:,:6]+=V[:,:,:,None]*j[:,:,None,:]
    return M,C,L+L.transpose(0,2,1,3),d

def loss(t,model):
    M,C,dC,D=system(t,model)
    inv=np.linalg.inv(C)
    n=len(model["fields"])
    Z=inv@M
    y=model["y"]
    z=(inv@y[:,:,None])[:,:,0]
    normal=M.transpose(0,2,1)@Z
    rhs=np.einsum("bij,bi->bj",M,z)
    prior,zero=model["prior"],model["brightness"]
    w=np.ones(len(y))
    nu=12.
    beta=zero
    for it in range(25):
        gram=prior+np.einsum("b,bij->ij",w,normal)
        proposal=np.linalg.solve(gram,prior@zero+w@rhs)
        diff=max(abs(proposal-beta))
        beta=proposal
        residual=M@beta-y
        r=Z@beta-z
        q=np.einsum("bi,bi->b",residual,r)
        w=(nu+18)/(nu+q)
        if diff<.00005:break
    need(diff<.05 and min(q)>=-1.e-6,"radiance_not_profiled")
    value=.5*(np.linalg.slogdet(C)[1].sum()+(nu+18)*np.log1p(q/nu).sum()+(beta-zero)@prior@(beta-zero))
    slopes=[]
    for e,ob in enumerate(model["eyes"]):
        b=beta[e*(n+2):(e+1)*(n+2)]
        drift=ob["relative"]@b[n:]
        slopes.append(np.column_stack((b[:n-1]+drift[:,None],np.full(len(drift),b[n-1]))).reshape(-1,9,n))
    jac=np.einsum("bijk,bij->bik",D,np.concatenate(slopes,axis=1))
    W=w[:,None]*r
    coef=inv-W[:,:,None]*r[:,None,:]
    gc=.5*np.einsum("bij,bijk->bk",coef,dC)
    grad=np.einsum("bij,bi->bj",jac,W)+gc
    # Conditional Fisher information of the same correlated pairs.
    partial=np.linalg.solve(gram,np.einsum("bik,bij->kj",w[:,None,None]*Z,jac))
    R=jac-M@partial
    H=np.einsum("bik,bij->kj",w[:,None,None]*R,inv@R)+partial.T@prior@partial
    mat=inv@dC.reshape(-1,18,18*7)
    curvature=mat.reshape(-1,18,18,7)
    H+=.5*np.einsum("bijk,bjil->kl",curvature,curvature)
    score=np.einsum("bij,bi->bj",R,W)+gc
    return dict(value=float(value),grad=grad.sum(0),info=H,cluster=score.T@score,
                energy=float(np.median(q)/18.),balance=float(diff),levels=beta.tolist())

def solve(images,s,start,blur,steps=20,nmax=170):
    p=np.array(start,float)
    sc=unpack(s["table"])
    z=geometry(p,sc)[0][2]
    mm=z/sc[-1][0]
    scale=np.r_[mm,mm,mm/max(p[3:]),mm,mm,mm,.25]
    model=set_up(images,s,p,nmax=nmax)
    t=np.r_[p,blur]
    initial=cur=loss(t,model)
    lm=.02
    hits=0
    settled=False
    for i in range(steps):
        gram=cur["info"]*scale[:,None]*scale
        step=np.linalg.solve(gram+np.diag(lm*np.maximum(.2,np.diag(gram))),-cur["grad"]*scale)
        motion=float(max(abs(step)))
        if motion<.0008 and lm<.5:
            settled=True
            break
        update=t+step*scale/max(1.,motion/1.15)
        try:
            need(.46<update[6]<1.9 and min(update[3:6])>2.5 and sc[1]>3.+update[5],"unsafe_update")
            moves=loss(update,model)
        except FAIL:
            lm*=5.
            continue
        if moves["value"]>=cur["value"]:
            lm*=5.
            continue
        t=update
        gain=cur["value"]-moves["value"]
        cur=moves
        hits+=1
        if gain<.0005 and motion<.01 and lm<.5:
            settled=True
            break
        lm=max(.0001,lm/3.)
    need(hits>0,"no_progress")
    drift=0.
    for eye,ob in enumerate(model["eyes"]):
        uv,faces=panels(t[:6],*sc,eye)
        need(shape_ok(ob,uv,faces),"facet_switch")
        drift=max(drift,float(np.max(np.linalg.norm(uv-project_jacobian(p,*sc,eye)[0],axis=1))))
    need(drift<=4.5,"out_of_patch")
    return t[:6],dict(steps=i+1,updates=hits,converged=settled,drift=drift,blur=float(t[6]),
           gain=initial["value"]-cur["value"],tiles=len(model["y"]),sensitivity=sensitivity([cur],t[:6]),
           energy=cur["energy"],balance=cur["balance"],levels=cur["levels"])
