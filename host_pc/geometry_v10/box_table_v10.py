"""Plane-constrained cuboids in diagnostic *baseline units*.

Current Q6 pixels supply a table and signed relief independently of edges.
A gap in the support can bound a search but is never a depth measurement.
"""
import numpy as np,cv2
from . import box_support_v10 as sup,box_face_v10 as core
from .box_corner_v10 import coords
from .box_optics_v10 import rail
UNIT=np.array([[-.5,-.5],[.5,-.5],[.5,.5],[-.5,.5]])
VTX=np.column_stack((np.tile(UNIT,(2,1)),np.repeat([1.,0.],4)))
A=np.arange(72)*(2.*np.pi/72)
DIR=np.column_stack((np.cos(A),np.sin(A)))
YAWS=np.arange(0.,90.,2.)*np.pi/180
def turn(t):
    c,s=np.cos(t),np.sin(t)
    return np.stack((c,-s,s,c),-1).reshape(np.shape(t)+(2,2))
SWEEP=turn(YAWS)
def basis(t):
    side=np.array([1.,0.,0.])-t.down[0]*t.down
    side/=np.linalg.norm(side)
    return np.column_stack((side,np.cross(-t.down,side)))
def select_blob(g,tab):
    """Fillable holes are only segmentation proposals, dependent on Q6 seeds."""
    yy,xx=np.ogrid[:g.shape[0],:g.shape[1]]
    d=g/64.
    p=tab.prediction
    measured=(d>1.25)&(d<96)&(3*xx-d>4)
    visible=(tab.footprint>0)&(p>1.45)
    # Allow a shallow elevated face if it is bounded by table evidence.
    gap=max(.19,2.65*tab.noise)
    known=measured&(abs(d-p)<gap)
    elevated=measured&visible&(d>p+gap)
    if elevated.sum()<18:return
    strong=(elevated&(d>p+1.32*gap))
    local=cv2.boxFilter(known.astype("f"),-1,(5,5))
    dense=cv2.boxFilter(strong.astype("f"),-1,(3,3))
    residual=np.clip((d-p)/gap,-1.25,1.25)
    def boxavg(v):return cv2.boxFilter(v.astype("f"),-1,(5,5))
    hits=boxavg(measured&visible)
    signed=boxavg(residual*measured*visible)
    # Small relief can be significant across a patch even when a single
    # sample falls within the table's inlier band. Ignore unsupported gaps.
    lift=(hits>.08)&(signed>np.maximum(.068,.565*hits))
    uncovered=(local<min(.23,.38*tab.coverage))|(dense>.32)|lift
    open_area=uncovered&visible
    open_area=cv2.morphologyEx(open_area.astype("u1"),cv2.MORPH_OPEN,np.ones((3,3),'u1'))
    open_area=cv2.morphologyEx(open_area,cv2.MORPH_CLOSE,np.ones((5,5),'u1'))
    count,ids,stats,_=cv2.connectedComponentsWithStats(open_area)
    if count<=1:return
    groups=[]
    for j in np.argsort(-stats[1:,4])[:14]+1:
        x,y,w,h,size=stats[j]
        if min(w,h)<5 or size<40 or size>.42*g.size or size<.32*w*h:continue
        if min(x,y,214-x-w,160-y-h)<2:continue
        seg=ids==j
        gate=cv2.dilate(seg.astype("u1"),np.ones((5,5),'u1'))>0
        seeds=gate&strong
        hits=int(seeds.sum())
        active=(gate&elevated)
        if hits<10 or hits<.012*size or active.sum()<20:continue
        # A group of true Q6 points should be spread in two spatial directions.
        Y,X=np.nonzero(active)
        sx,sy=np.ptp(X)+1,np.ptp(Y)+1
        if sx<.34*w or sy<.34*h:continue
        med=float(np.median(d[seeds]-p[seeds]))
        if med<1.30*gap:continue
        centre=((x+w/2.-106.)/106.)**2+((y+h/2.-80.)/80.)**2
        score=np.sqrt(hits*size)*(size/(w*h))/(1.+1.75*centre)
        groups.append((score,j))
    if not groups:return
    ordered=sorted(groups,reverse=True)
    if len(ordered)>1 and ordered[1][0]>.7*ordered[0][0]:return
    obj=(ids==ordered[0][1]).astype('u1')
    outer=cv2.dilate(obj,np.ones((5,5),'u1'))>0
    # Local support ring. A gap at the horizon must not be declared a roof.
    ring=(cv2.dilate(obj,np.ones((19,19),'u1'))>0)&~outer
    if (ring&known).sum()<max(38,.20*ring.sum()):return
    interior=(obj>0)&measured&visible&(d>p+max(.055,tab.noise*.8))
    j,i=np.nonzero((elevated&outer)|interior)
    pts=np.column_stack((3*i,3*j,d[j,i]))
    return obj,pts
def outline(obj):
    # Midpoint extrapolation over the four sides of each sampled boundary cell.
    er=cv2.erode(obj,np.ones((3,3),'u1'))
    j,i=np.nonzero(obj&~er)
    contour=np.column_stack((i,j)).astype(float)*3.
    if len(contour)<12:return
    T=contour@DIR.T
    # Approximate half a grid sample lost to contour quantization and gating.
    return T.min(0)-1.55
def rays(pts,t):
    return np.column_stack(((pts[:,:2]-t.cam.origin)/t.cam.focal,np.ones(len(pts))))
def model(q,t,U):
    axes=U@turn(q[2])
    shape=VTX[:,:2]*q[3:5]
    xyz=shape@axes.T+U@q[:2]+(t.distance-VTX[:,2:]*q[5])*t.down
    J=np.empty((8,3,6))
    J[:,:,:2]=U
    J[:,:,2]=shape[:,0:1]*axes[:,1]-shape[:,1:2]*axes[:,0]
    J[:,:,3:5]=axes[None,:,:]*VTX[:,None,:2]
    J[:,:,5]=-VTX[:,2:]*t.down
    return xyz,J
def pixels(xyz,J,eye,t):
    z=xyz[:,2:]
    r=(xyz[:,:2]-[float(eye),0.])/z
    return r*t.cam.focal+t.cam.origin-[eye*t.cam.dc,0.],(J[:,:2]-J[:,2:]*r[:,:,None])*(t.cam.focal[None,:,None]/z[:,:,None])
def shape_ok(q,t):
    return (np.isfinite(q).all() and min(q[3:])>.08 and max(q[3:])<35*min(q[3:])
            and q[5]<t.distance*.92)
def plane_err(q,t,UV,s):
    """Intersection of current rays with the *entering* surfaces, in pixels."""
    R=turn(q[2]);center=q[:2]@R
    d=s*(t.cam.fx/(t.distance-q[5]))
    a=np.zeros((len(d),6))
    a[:,5]=d/(t.distance-q[5])
    face=np.full(len(d),2)
    for k,v in enumerate(center):
        near=v-np.sign(v)*.5*q[3+k]
        if near*v<=0:continue
        n=R[:,k]
        pred=UV@n*(t.cam.fx/near)
        mask=pred<d
        if not mask.any():continue
        dv=np.zeros(6)
        dj=R[:,1] if k==0 else -R[:,0]
        dv[:2]=n
        dv[2]=q[:2]@dj
        dv[3+k]=-.5*np.sign(v)
        d[mask]=pred[mask]
        a[mask]=(-d[mask,None]/near)*dv
        a[mask,2]+=(t.cam.fx/near)*(UV[mask]@dj)
        face[mask]=k
    return d+t.cam.dc,a,face
def swept_points(x,t):
    # Removing the table marks a gap where the table is occluded in either
    # eye. Bring right corners onto the disparity plane of the TABLE, not
    # the object. A single left silhouette overestimates the object's width.
    alpha,beta,c=t.p
    img=x[...,:2]*(t.cam.focal/x[...,2:])+t.cam.origin
    dd=t.cam.fx/x[...,2]+t.cam.dc
    shift=(dd-alpha*img[...,0]-beta*img[...,1]-c)/(1.-alpha)
    return img,shift

def seeds(target,pts,t,U):
    # A tangent inequality has one supporting vertex. At fixed yaw the unknown
    # centre, footprint and height are linear. Sweep yaw with no size template.
    if target.ndim==2:
        real=np.tile(DIR,(2,1))
        active=np.repeat([False,True],len(DIR))
        norm=np.column_stack((real*t.cam.focal/t.cam.fx,(real@t.cam.origin-real[:,0]*t.cam.dc*active-target.ravel())/t.cam.fx))
    else:
        alpha,beta,c=t.p
        real=DIR.copy()
        active=real[:,0]>.0
        real[active,0]/=1.-alpha
        real[active,1]+=beta*real[active,0]
        norm=np.column_stack((real*t.cam.focal/t.cam.fx,(real@t.cam.origin+real[:,0]*(c-t.cam.dc)*active-target)/t.cam.fx))
    tangent=norm@U
    v=norm@t.down
    theta=SWEEP
    total=len(theta)
    b=-v*t.distance+norm[:,0]*active
    C=np.concatenate((np.broadcast_to(tangent,(total,len(v),2)),
                      -.5*np.abs(tangent@theta),
                      np.broadcast_to(np.minimum(-v,0.),(total,len(v)))[:,:,None]),axis=2)
    M=C.transpose(0,2,1)
    fits=np.linalg.solve(M@C+np.eye(5)*1.e-8,(M@b)[:,:,None])[:,:,0]
    # Alternative height anchor from a horizontal roof, when supported.
    u=pts[:,0];y=pts[:,1];d=pts[:,2]
    Z=t.distance*(1.-(t.p[0]*u+t.p[1]*y+t.p[2]-t.cam.dc)/(d-t.cam.dc))
    hh=np.quantile(Z,.86)
    sd=t.distance*t.noise/np.median(d)
    valid=(Z>hh-max(.13*hh,2.4*sd))&(Z<hh+max(.18*hh,3.*sd))
    if valid.sum()>=12:
        z=np.median(Z[valid])
        w=np.sum(C[:,:,4]**2,axis=1)*.50
        A=M@C+np.eye(5)*1.e-8
        B=M@b
        A[:,4,4]+=w;B[:,4]+=w*z
        other=np.linalg.solve(A,B[:,:,None])[:,:,0]
        fits=np.concatenate((fits,other))
        theta=np.tile(theta,(2,1,1))
    q=np.column_stack((fits[:,:2],np.arctan2(theta[:,1,0],theta[:,0,0]),fits[:,2:]))
    ok=(fits[:,2:].min(1)>.08)&(fits[:,2:].max(1)<35*fits[:,2:].min(1))&(fits[:,4]<.92*t.distance)
    return q[ok]

def rank(hypotheses,u,v,target,t,U):
    q=hypotheses
    R=turn(q[:,2]);axes=U@R
    size=q[:,None,3:5]*VTX[None,:,:2]
    xx=size@axes.transpose(0,2,1)+(q[:,:2]@U.T)[:,None,:]+(t.distance-q[:,5,None,None]*VTX[None,:,2:])*t.down
    z=xx[:,:,2:]
    xy,shift=swept_points(xx,t)
    if target.ndim==2:
        xr=xy.copy()
        xr[:,:,0]-=t.cam.fx/xx[:,:,2]+t.cam.dc
        support=np.column_stack(((xy@DIR.T).min(1)-target[0],(xr@DIR.T).min(1)-target[1]))
    else:
        support=(xy@DIR.T-shift[:,:,None]*np.maximum(0.,DIR[:,0])[None,None,:]).min(1)-target
    edge=np.mean(np.hypot(support,1.)-1.,axis=1)
    rays2,d=u[:,:2],u[:,2]
    center=np.sum(q[:,:2,None]*R,axis=1)
    near=center-.5*np.sign(center)*q[:,3:5]
    zz=v[None,:]*t.cam.fx/(t.distance-q[:,5,None])
    for k in (0,1):
        side=near[:,k]
        dist=(R[:,:,k]@rays2.T)*(t.cam.fx/np.where(abs(side)>.005,side,.005))[:,None]
        zz=np.where((center[:,k]*side<.002)[:,None],zz,np.minimum(zz,dist))
    residual=np.abs(zz+t.cam.dc-d[None,:])
    w=max(.18,1.6*t.noise)
    err=np.minimum(4.,np.hypot(residual/w,.6)-.6).mean(1)
    return np.where(z.min((1,2))>t.cam.fx/98.,edge+2.7*err,1.e9)
def loc_terms(q,target,t,U,uv,v,d,clip):
    xyz,J=model(q,t,U)
    if xyz[:,2].min()<t.cam.fx/100:return
    if target.ndim==2:
        offsets=[];JM=[]
        for eye in (0,1):
            im,j=pixels(xyz,J,eye,t)
            D=im@DIR.T
            winner=D.argmin(0)
            offsets.append(D.min(0)-target[eye])
            JM.append(np.einsum("ni,nik->nk",DIR,j[winner]))
        deviation=np.concatenate(offsets)
        J1=np.vstack(JM)
    else:
        im,j=pixels(xyz,J,0,t)
        _,shift=swept_points(xyz,t)
        along=np.maximum(0.,DIR[:,0])
        D=im@DIR.T-shift[:,None]*along[None,:]
        winner=D.argmin(0)
        deviation=D.min(0)-target
        ds=(-(t.cam.fx/xyz[:,2:]**2)*J[:,2,:]-t.p[0]*j[:,0,:]-t.p[1]*j[:,1,:])/(1.-t.p[0])
        J1=np.einsum("ni,nik->nk",DIR,j[winner])-ds[winner]*along[:,None]
    pred,J2,face=plane_err(q,t,uv,v)
    sd=max(.16,1.35*t.noise)
    error=(pred-d)/sd
    w1=1./np.hypot(1.,deviation/clip)
    w2=(1./(1.+(error/(1.+clip))**2))*(1.65*len(DIR)/len(d))
    H=(J1.T*w1)@J1+(J2.T*w2)@J2/sd**2
    b=-(J1.T*w1)@deviation-(J2.T*w2)@error/sd
    obj=np.mean(np.hypot(deviation,1.)-1)+2.70*np.mean(np.minimum(4.,np.hypot(error,.60)-.60))
    return H,b,float(obj)
def damping(q):
    # Damping approximates a one-pixel change at the measured range.
    diag=np.array([.13,.13,.055,.19,.19,.13])
    return np.diag(1./diag**2)
def fit_start(t,U,pts,target):
    proposals=seeds(target,pts,t,U)
    if not len(proposals):return
    subset=pts[np.linspace(0,len(pts)-1,min(len(pts),340),dtype=int)]
    X=rays(subset,t)
    uv=X@U
    v=X@t.down
    d=subset[:,2]
    sc=rank(proposals,np.column_stack((uv,d)),v,target,t,U)
    best=None
    seen=[]
    for j in np.argsort(sc):
        q=proposals[j].copy()
        if sc[j]>min(25.,sc.min()+2.5):break
        if any(abs(np.sin(2*(p[2]-q[2])))<.33 and abs(q[5]-p[5])<.28*p[5] for p in seen):continue
        seen.append(q.copy())
        for clip in (3.,2.2,1.7,1.3,1.0,.8):
            row=loc_terms(q,target,t,U,uv,v,d,clip)
            if row is None:break
            H,b,obj=row
            if best is None or obj<best[0]:best=obj,q.copy()
            step=np.linalg.solve(H+damping(q),b)
            if not np.isfinite(step).all():break
            candidate=q+step/max(1.,abs(step[2])/.15)
            if not shape_ok(candidate,t):break
            q=candidate
            if max(abs(step))<.0005:break
        if len(seen)>=3:break
    return best

def hull_edges(im):
    contour=cv2.convexHull(im.astype('f'),returnPoints=False).ravel()
    if len(contour)<4:return
    return np.column_stack((contour,np.roll(contour,-1)))
def adjust(q0,target,pts,t,U,eyes,count=4):
    X=rays(pts,t)
    uv,v,d=X@U,X@t.down,pts[:,2]
    q=q0.copy()
    last=None
    for it in range(count+1):
        xyz,J=model(q,t,U)
        if xyz[:,2].min()<t.cam.fx/98:return last
        H=damping(q)
        b=H@(q0-q)*.035
        rows=loc_terms(q,target,t,U,uv,v,d,1.4)
        if rows is None:return last
        H1,b1,_=rows
        pred,J2,face=plane_err(q,t,uv,v)
        sd=max(.12,1.12*t.noise)
        delta=(d-pred)/sd
        w=(85./len(pts))/(1.+(delta/2.1)**2)
        H+=.070*H1+(J2.T*w)@J2/(sd*sd)
        b+=.070*b1+(J2.T*w)@delta/sd
        support=[];shifts=[]
        for eye,image in enumerate(eyes):
            im,j=pixels(xyz,J,eye,t)
            ix=hull_edges(im)
            if ix is None:return last
            A,z,weight,hits=rail(image,im,j,ix,None,int(it>1))
            weight=weight/np.maximum(1.,abs(z)/2.)
            H+=(A.T*weight)@A
            b+=(A.T*weight)@z
            support.append({tuple(sorted(e)):int(n) for e,n in zip(ix,hits)})
            shifts.extend(abs(z))
        dual={k:min(n,support[1].get(k,0)) for k,n in support[0].items()}
        actual=sum(v>=10 for v in dual.values())
        last=q,actual,dual,float(np.median(shifts)) if shifts else None
        if it==count or actual<2:return last
        change=np.linalg.solve(H,b)
        if not np.isfinite(change).all():return last
        candidate=q+change/max(1.,abs(change[2])/.065)
        if (not shape_ok(candidate,t) or np.max(abs(candidate[3:]/q0[3:]-1))>.40 or
                 np.max(abs(candidate[:2]-q0[:2]))>.7):return last
        q=candidate
        if np.linalg.norm(change)<.0005:break
    return last

def estimate(g,left,right,steps=4,cam=sup.NOMINAL,full=None):
    t=sup.solve(g,cam)
    if t is None:return dict(reason="table")
    data=dict(table=t.meta())
    a=select_blob(g,t)
    from . import box_silhouette_v10 as seg
    alt=seg.select(left,right,g,t)
    compatible=False
    if alt is not None:
        first,second,anchors,diag=alt
        px,py,w,h=first["box"]*2
        span=first["area"]*4.
        compatible=diag['compact']>.71
        if a is not None:
            yy,xx=np.nonzero(a[0])
            scale=span/(9*len(xx))
            overlap=np.mean((3*xx>=px-5)&(3*xx<=px+w+5)&(3*yy>=py-5)&(3*yy<=py+h+5))
            compatible&=(.63<scale<2.4 and overlap>.60 or diag["compact"]>.83 and (len(xx)<span*.07 or np.ptp(xx)>g.shape[1]*.56))
    proposals=[]
    if compatible:
        target=np.stack((seg.target(first,DIR),seg.target(second,DIR)))
        proposals.append((target,anchors,dict(data,samples=len(anchors),box=[int(px),int(py),int(px+w),int(py+h)],visual=diag)))
    if a is not None:
        obj,pts=a
        y,x=np.nonzero(obj)
        proposals.append((outline(obj),pts,dict(data,samples=len(pts),box=[3*int(x.min()),3*int(y.min()),3*int(x.max()),3*int(y.max())])))
    if not proposals:return dict(data,reason="foreground")
    # A texture boundary may cover only one of several faces, and the
    # silhouette of missing support may be larger than the actual box.
    # Score both hypotheses *before* running a full optical refinement.
    from dataclasses import replace
    first_failure=None
    usable=[]
    for target,pts,rec in proposals:
        row=resolve(t,left,right,steps,target,pts,rec)
        if 'pose' not in row:
            if first_failure is None:first_failure=row
            continue
        match=row["visual"]["compact"] if "visual" in row else .80
        excess=min(4.,row["edge_err"] if row["edge_err"] is not None else 4.)
        score=(4.0*match+min(row["edges"],6)*.21+row["coverage"]*.6
               -.16*row["cost"]-1.05*excess)
        row["support_score"]=float(score)
        usable.append((score,row,target,pts))
    if not usable:return first_failure
    usable.sort(key=lambda c:-c[0])
    if full is None:return usable[0][1]
    from . import box_static_v10 as static
    best=None
    for score,row,target,pts in usable:
        frame=replace(t)
        U=basis(frame)
        seed=np.array(row["pose"])
        q,diag=static.refine(full,frame,U,seed)
        row.update(before=seed.tolist(),static=diag,table=frame.meta())
        row=finish(q,row,pts,frame,U)
        stable=diag.get("accepted") and diag.get("converged")
        grade=score+float(diag.get("accepted",False))+3.*float(bool(stable))
        if best is None or grade>best[0]:best=grade,row
        if stable:break
    return best[1]

def resolve(t,left,right,steps,target,pts,data):
    if target is None:return dict(data,reason="outline")
    U=basis(t)
    start=fit_start(t,U,pts,target)
    if start is None:return dict(data,reason="seed")
    cost,q=start
    data.update(cost=float(cost),seed=q.tolist())
    result=adjust(q,target,pts,t,U,(left,right),steps)
    if result is None:return dict(data,reason="adjust")
    q,strong,duo,err=result
    data.update(edges=strong,confirmed={str(i)+str(j):n for (i,j),n in duo.items()},edge_err=err)
    return finish(q,data,pts,t,U)

def finish(q,data,pts,t,U):
    xyz,J=model(q,t,U)
    uv,Q=pixels(xyz,J,0,t)
    X=rays(pts,t)
    pred,_,side=plane_err(q,t,X@U,X@t.down)
    residual=pred-pts[:,2]
    inlier=abs(residual)<max(.4,2.75*t.noise)
    groups=np.bincount(side[inlier],minlength=3)
    data.update(pose=q.tolist(),span=q[3:].tolist(),
          range=xyz.mean(0).tolist(),poly=uv.tolist(),xyz=xyz.tolist(),
          planes=groups.tolist(),depth_err=float(np.median(abs(residual))),
          coverage=float(inlier.mean()),reason="candidate")
    return data

