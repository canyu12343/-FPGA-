"""Independent binocular edge refinement for *relative* cuboids.
The only depth samples used here are the trusted FPGA codes. There is no
photometric stereo search between eyes. Both observations of a projected
physical edge use a common, rigid cuboid update.
"""
import numpy as np
import cv2
from .box_face_v10 import F_NOMINAL as F,image_uv
from .box_corner_v10 import coords
# Ordering agrees with image_uv. Last four points are on the back plane.
IND=np.array([[-.5,-.5,0],[.5,-.5,0],[.5,.5,0],[-.5,.5,0],
              [-.5,-.5,1],[.5,-.5,1],[.5,.5,1],[-.5,.5,1]],float)
def spin(vec):
    x,y,z=vec
    return np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
def geometry(centre,R,L):
    d=(IND*L)@R.T
    xyz=centre+d
    dp=np.empty((8,3,9))
    dp[:,:,:3]=np.eye(3)
    dp[:,:,3:6]=np.transpose(np.cross(np.eye(3)[None,:,:],d[:,None,:]),(0,2,1))
    dp[:,:,6:]=R[None,:,:]*IND[:,None,:]
    return xyz,dp
def physical_edges(main):
    e=[[k,(k+1)%4] for k in range(4)]
    if main is not None:
        k=main;j=(k+1)%4
        e.extend([[k+4,j+4],[k,k+4],[j,j+4]])
    return np.array(e)
def differential(xyz,jac,right):
    uv=image_uv(xyz,right)
    J=(jac[:,:2]*F-(uv-[320.,240.])[:,:,None]*jac[:,2:3])/xyz[:,2:,None]
    return uv,J
def rail(image,uv,J,ix,which,stage):
    # All 4-7 edges are sampled with two calls to remap, in the *same eye*.
    q=uv[ix]
    lines=q[:,1]-q[:,0]
    length=np.maximum(1.,np.linalg.norm(lines,axis=1))
    normals=np.stack((-lines[:,1],lines[:,0]),axis=1)/length[:,None]
    radius=np.clip(.045*length+1.0,3.25,7.0) if stage==0 else np.clip(.025*length+1.,2.25,4.0)
    if which is not None:
        # A projected top/bottom or another visible flank can be just a
        # few pixels wide. Do not pull its front seam onto the brighter
        # background boundary. Image winding here is clockwise in pixel axes.
        dx=uv[ix[:4]+4].mean(1)-q[:4].mean(1)
        signed=np.sum(dx*normals[:4],axis=1)
        radius[:4]=np.where(signed<-1.25,np.minimum(radius[:4],-.39*signed),radius[:4])
        span=abs((q[4].mean(0)-q[which].mean(0))@normals[which])
        radius[4]=min(radius[4],.4*span)
        radius[which]=min(radius[which],.4*span)
        radius[5:]=np.minimum(radius[5:],3.0)
    t=np.linspace(.08,.92,21)
    centre=q[:,0,None,:]+lines[:,None,:]*t[None,:,None]
    # Coordinates refer to the original 640 x 480. Each thumbnail sample
    # averages pixels 2i and 2i+1; its centre in that system is 2i+0.5.
    z=np.arange(-21.,22.)*.5
    p=centre[:,:,None,:]+z[None,None,:,None]*normals[:,None,None,:]
    co=((p-.5)*.5).astype('f').reshape(-1,len(z),2)
    val=cv2.remap(image.astype('f',copy=False),co,None,cv2.INTER_LINEAR,borderMode=cv2.BORDER_REPLICATE).reshape(len(ix),len(t),-1)
    dz=val[:,:,6:]-val[:,:,:-6]
    grid=z[3:-3]
    # For a busy background the direction of a valid step can reverse
    # between scanlines. Compare to a local *inside* plateau in that case.
    # Use only the predicted exterior. Never search the opposing image.
    inside=uv[:4].mean(0)-q.mean(1)
    sign_in=np.where(np.sum(inside*normals,axis=1)>=0,1.,-1.)
    base=np.where(sign_in[:,None,None]>0,val[:,:,-9:-3],val[:,:,3:9])
    out=np.where(sign_in[:,None,None]>0,val[:,:,3:9],val[:,:,-9:-3])
    broad=np.mean(np.std(out,axis=2),axis=1)
    tight=np.mean(np.std(base,axis=2),axis=1)
    mixed=(broad>np.maximum(6.,1.4*tight))&(tight<16.)
    # A weak interior anchor may itself lie in a printed stroke.
    plateau=np.median(base,axis=2,keepdims=True)
    dis=np.abs(val-plateau)
    pattern=sign_in[:,None,None]*(dis[:,:,:-6]-dis[:,:,6:])
    strength=np.where(mixed[:,None,None],pattern,0.)
    grade=np.mean(np.clip(strength,-46.,46.),axis=1)
    # Fit consistently oriented steps, not arbitrary texture transitions.
    guide=np.abs(np.mean(np.clip(dz,-48.,48.),axis=1))
    guide=np.where(mixed[:,None],np.maximum(0.,.25*guide+.75*grade),guide)
    allowed=np.abs(grid[None,:])<=radius[:,None]
    score=guide*allowed/(1+(.55*grid[None,:]/np.maximum(radius[:,None],.6))**2)
    mx=np.argmax(score,1)
    offset=grid[mx]
    sign=np.sign(np.mean(dz,axis=1)[np.arange(len(q)),mx])
    strength=np.where(mixed[:,None,None],pattern,dz*sign[:,None,None])
    region=(abs(grid[None,:]-offset[:,None])<3.25)&(abs(grid[None,:])<radius[:,None]+.5)
    peak=strength*region[:,None,:]
    sh=peak.max(2)
    weights=np.maximum(peak,0.)**2
    total=weights.sum(2)
    shift=(weights@grid)/np.maximum(1.e-8,total)
    good=(sh>5)&(total>48)&(abs(shift-offset[:,None])<2.8)
    agreed=np.mean(good,axis=1)
    keep=(agreed>.5)&(length>10)&(radius>1.4)&(score.max(1)>5.)
    safe=(centre[:,:,0]>4)&(centre[:,:,0]<635)&(centre[:,:,1]>4)&(centre[:,:,1]<475)
    gi=good&safe&keep[:,None]
    jedge=(J[ix]*normals[:,None,:,None]).sum(2)
    row=(jedge[:,0,None,:]*(1-t[None,:,None])+jedge[:,1,None,:]*t[None,:,None])
    # Cap weight per physical edge. Samples in the same thumbnail share blur.
    objw=np.minimum(sh/22.,1.)*np.minimum(1.,length[:,None]/35.)
    return row[gi],shift[gi],objw[gi],gi.sum(1)

def plane_rows(Q,C,A,L,plane,sd):
    X=Q-C
    if plane<0:
        normal=A[:,2]
        b=0;dim=-1
    else:
        dim=1-(plane%2)
        normal=A[:,dim]*(1 if plane in (0,3) else -1)
        b=L[dim]*.5
    r=X@normal+b
    dev=sd*abs(float(C@normal-b))*Q[:,2]/F
    dev=np.maximum(.5*Q[:,2]/F,dev)
    delta=r/dev
    w=1./np.maximum(1.,(delta/2.5)**2)
    w*=min(1.,72/max(1,len(Q)))
    J=np.zeros((len(r),9))
    J[:,:3]=-normal
    J[:,3:6]=np.cross(normal,X)
    if dim>=0:J[:,6+dim]=.5
    return J/dev[:,None],-delta,w
def refine(data,pts,images,k,depth,steps=3):
    V=data['V']
    C=V.mean(0);S=data['dims']
    L=np.array([*S,depth])
    R=np.column_stack((data["R"],data['n']))
    ix=physical_edges(k)
    t=coords(pts)
    local=(t-C)@R
    x,y,z=local.T
    sd=max(.075,1.48*data['res'])
    cen=(abs(x)<S[0]*.43)&(abs(y)<S[1]*.43)&(abs(z)<np.maximum(.075,sd*3.2*t[:,2]**2/F))
    if cen.sum()<30:return
    front=t[cen][::max(1,cen.sum()//320)]
    side=None
    if k is not None:
        d=k%2
        target=1-d
        off=local[:,target]*(1 if k in (3,0) else -1)+.5*S[target]
        far=(z>.12*depth)&(z<depth*1.06)&(abs(local[:,d])<.49*S[d])
        wall=far&(abs(off)<np.maximum(.055,2.8*sd*t[:,2]**2/F))
        side=t[wall][::max(1,wall.sum()//220)]
    pri=np.maximum(np.array([.08,.08,.25,.03,.03,.025,.15,.15,.19]),1.e-4)
    A=np.diag(1/(pri*pri))
    for it in range(steps):
        xyz,jac=geometry(C,R,L)
        if np.min(xyz[:,2])<=0:return
        H=A.copy()
        rhs=np.zeros(9)
        def add(J,r,weights):
            jt=J.T*weights
            H[:]+=jt@J
            rhs[:]+=jt@r
        add(*plane_rows(front,C,R,L,-1,sd))
        if k is not None and side is not None and len(side)>12:
            add(*plane_rows(side,C,R,L,k,sd))
        support=[]
        for eye,img in enumerate(images):
            uv,du=differential(xyz,jac,eye)
            J,shift,w,total=rail(img,uv,du,ix,k,it)
            add(J,shift,w/np.maximum(1.,abs(shift)/1.7))
            support.append(total)
        if (np.minimum(*support)[:4]>=10).sum()<2:return
        change=np.linalg.solve(H,rhs)
        if not np.isfinite(change).all() or np.max(abs(change[3:6]))>.20:return
        R=cv2.Rodrigues(change[3:6])[0]@R
        C=C+change[:3]
        L=L+change[6:]
        if np.min(L)<=0:return
        if np.linalg.norm(change)<.0007:break
    end=C+(IND*L)@R.T
    if np.max(abs(image_uv(end[:4])-image_uv(V)))>10. or np.max(abs(L[:2]/S-1))>.125:return
    if k is not None and abs(L[2]/depth-1)>.21:return
    return dict(V=end[:4],R=R[:,:2],n=R[:,2],dims=L[:2],depth=float(L[2]),support=np.array(support))

def contrast(V,n,k,extent,images):
    # Check for a transition in local contrast when the polarity changes
    # along the contour (e.g. cable crossing and high-frequency background).
    pts=V[[k,(k+1)%4]]
    values=[]
    for right,im in enumerate(images):
        F=image_uv(pts,right)
        B=image_uv(pts+extent*n,right)
        l=B[1]-B[0]
        length=np.linalg.norm(l)
        if length<22:return []
        a=np.array([-l[1],l[0]])/length
        gap=float((F.mean(0)-B.mean(0))@a)
        if abs(gap)<8:return []
        if gap<0:a=-a
        h=min(7.,.67*abs(gap))
        t=np.linspace(.09,.91,32)
        q=B[0]+l[None,:]*t[:,None]
        z=np.linspace(-h,h,15)
        coords=(q[:,None,:]+z[None,:,None]*a-.5)*.5
        p=cv2.remap(im,coords.astype('f'),None,cv2.INTER_LINEAR,borderMode=cv2.BORDER_REPLICATE)
        p=p.astype(float)
        inner=np.median(p[:,-4:],axis=1,keepdims=True)
        flat=np.median(abs(p[:,-4:]-inner))
        change=abs(p[:,:5]-inner).mean(1)
        border=np.max(abs(p[:,6:11]-p[:,3:8]),axis=1)
        base=np.max(abs(p[:,11:]-p[:,8:12]),axis=1)
        required=max(6.,float(flat)*4)
        valid=np.mean((change>required)&(border>required*.68))
        ratio=float(np.median(border)/max(3.,np.median(base)))
        values.append([float(valid),ratio,float(np.median(change)),float(flat)])
    return values

