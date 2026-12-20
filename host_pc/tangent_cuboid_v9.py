"""Training candidate. Projective support lines of an upright box on an observed plane.
Camera coordinates in millimetres. No known object size, aspect ratio or pitch.
"""
import numpy as np
import cv2
from scipy.optimize import least_squares
from plane_model_v7 import mad
from udp_contest_v9 import reliable
from metrology_v6 import canonicalize_pair
from observed_cuboid_v9 import camera_rays,support
from rigid_kernels_v9 import project_jacobian
from edge_bundle_v9 import KEYS
from silhouette_v71 import rot
from desk_registration_v9 import register


def base(q6,conf,cal,observed=None):
    cam=tuple(float(cal[k]) for k in KEYS)
    fx,fy,cx,cy,B,dcx=cam
    if min(fx,fy,B)<=0 or not np.isfinite(cam).all():raise ValueError("invalid_camera")
    fb=fx*B
    if observed:
        n,b,sd=observed
        n=np.asarray(n,float)
    else:
        rays=camera_rays(q6.shape,*cam[:4])
        d,v,_,w=canonicalize_pair(q6,6,dcx,conf,True)
        v&=reliable(q6,conf)&(d>fb/12000)&(d<fb/120)
        floor=support(rays,d,v,w,fb,None)
        n,b=floor["n"],floor["d"]
        sd=max(1/(64*np.sqrt(12)),float(mad((d-floor["desk"])[floor["mask"]])))
    if (not np.isfinite(np.r_[n,b,sd]).all() or n.shape!=(3,) or abs(n[0])>.99 or b<=3
            or abs(np.linalg.norm(n)-1.)>1.e-4 or sd<=0):raise ValueError("invalid_table")
    a=np.cross(n,[1.,0.,0.])
    a/=np.linalg.norm(a)
    return (n,b,np.column_stack((a,np.cross(n,a))),cam),float(sd)


def candidates(image,samples,sign):
    h,w=image.shape
    values=image[samples]
    level=np.median(values)
    sigma=max(2.,float(mad(values)))
    contrast=sign*(image-level)
    blob=(contrast>max(9.,3.*sigma)).astype("u1")
    blob=cv2.morphologyEx(blob,cv2.MORPH_OPEN,np.ones((3,3),"u1"))
    num,labels,stats,center=cv2.connectedComponentsWithStats(blob,8)
    keep=np.flatnonzero(stats[1:,4]>=64)+1
    for i in sorted(keep,key=lambda j:stats[j,4],reverse=True)[:10]:
        x,y,a,b,count=map(int,stats[i])
        if min(x,y,w-a-x,h-b-y)<4 or min(a,b)<6 or count<.32*a*b:continue
        local=(labels[y:y+b,x:x+a]==i)
        value=float(np.median(contrast[y:y+b,x:x+a][local]))
        # Relax the seed threshold only in this crop. No box at a known location is assumed.
        pad=max(12,min(a,b)//2)
        x0,x1=max(0,x-pad),min(w,x+a+pad)
        y0,y1=max(0,y-pad),min(h,y+b+pad)
        z=contrast[y0:y1,x0:x1]
        mask=cv2.morphologyEx((z>max(.5*value,2.25*sigma)).astype("u1"),cv2.MORPH_CLOSE,np.ones((3,3),"u1"))
        _,lab,st,cent=cv2.connectedComponentsWithStats(mask,8)
        ids=lab[y-y0:y-y0+b,x-x0:x-x0+a][local]
        if not ids.any():continue
        k=1+np.bincount(ids[ids>0])[1:].argmax()
        u,v,t,r,area=map(int,st[k])
        if min(u,v,x1-x0-u-t,y1-y0-v-r)<1 or area<.4*t*r:continue
        line=max(cv2.findContours((lab==k).astype("u1"),cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_NONE)[0],key=len)
        path=line.reshape(-1,2).astype(float)+[x0,y0]
        hull=cv2.contourArea(cv2.convexHull(line))
        if len(path)<30 or cv2.contourArea(line)<.80*hull:continue
        yield dict(path=path,center=cent[k]+[x0,y0],area=area,polarity=sign,contrast=value/sigma)


def contours(images,q6,c,scene,sd):
    n,b,basis,cam=scene
    h,w=q6.shape
    fx,fy,cx,cy,B,dcx=cam
    p=-n*(fx*B/b)
    v,u=np.ogrid[:h,:w]
    desk=p[0]*(u-cx)/fx+p[1]*(v-cy)/fy+p[2]
    d=q6.astype(float)/64.-dcx
    valid=reliable(q6,c)&(desk>fx*B/12000)&(d>fx*B/12000)&(d<fx*B/120)
    ok=valid&(np.abs(d-desk)<max(.12,4*sd))
    y,x=np.nonzero(ok)
    if len(x)<500:raise ValueError("sparse_support")
    take=max(1,len(x)//10000)
    y,x=y[::take],x[::take]
    xr=np.rint(x-d[y,x]-dcx).astype(int)
    inside=(xr>2)&(xr<w-3)
    if inside.sum()<400:raise ValueError("no_matching_desk")
    tick=((y[inside],x[inside]),(y[inside],xr[inside]))
    blur=[cv2.GaussianBlur(im.astype("f"),(0,0),1.25) for im in images]
    best=None
    for sign in (1,-1):
        a,r=[list(candidates(im,s,sign)) for im,s in zip(blur,tick)]
        if not r:continue
        for left in a:
            pts=left["path"].astype("i")
            x0,y0,s,t=cv2.boundingRect(pts)
            mask=np.zeros((t,s),"u1")
            cv2.fillPoly(mask,[pts-[x0,y0]],1)
            sl=np.s_[y0:y0+t,x0:x0+s]
            hit=valid[sl]&(mask>0)&(d[sl]>desk[sl]+2.5*sd)
            if hit.sum()<20:continue
            observed=float(np.median(d[sl][hit])+dcx)
            for right in r:
                du,dv=left["center"]-right["center"]
                gap=abs(du-observed)
                if (du<dcx or gap>max(4.,observed*.25) or abs(dv)>max(3.,.10*t)
                        or not .6<left["area"]/right["area"]<1.67):continue
                score=hit.sum()*min(left["contrast"],right["contrast"])/(1.+.2*gap+.2*abs(dv))
                if best is None or score>best[0]:best=(score,(left,right))
    if not best:raise ValueError("no_stereo_silhouette")
    return best[1]


def supports(edges,cam,dy,count=96):
    """Turn subpixel support coordinates into 3-D tangent plane normals."""
    fx,fy,cx,cy,B,dcx=cam
    theta=np.arange(count)*(2.*np.pi/count)
    dirs=np.column_stack((np.cos(theta),np.sin(theta)))
    planes=[]
    bound=[]
    for eye,edge in enumerate(edges):
        if "path" in edge:
            p=edge["path"]
            # Smooth only along the connected border. Compensate the half-pixel
            # inward offset of an integer foreground contour.
            p=sum(np.roll(p,j,axis=0) for j in range(-2,3))/5.
            coord=(p@dirs.T).min(axis=0)-.5
        else:coord=np.min(edge["vertices"]@dirs.T,axis=0)
        normals=np.column_stack((dirs*[fx,fy],dirs@[cx-eye*dcx,cy+eye*dy]-coord))
        planes.append(normals)
        bound.append(coord)
    return dirs,np.vstack(planes),np.array(bound)


def dimensions(edges,scene,dy=0.):
    """For fixed yaw the center coordinates, two spans and height are linear.
    For every inward plane w, min(w·(vertex-eye)) = 0 at the support vertex.
    The eye origins differ by exactly the rectified baseline.
    """
    n,b,basis,cam=scene
    dirs,planes,target=supports(edges,cam,dy)
    dot=planes@n
    origin=np.zeros(len(dot))
    origin[len(dirs):]=planes[len(dirs):,0]*cam[4]
    rhs=dot*b+origin
    rad=np.arange(90)*(np.pi/180.)
    flat=planes@basis
    axes=np.stack([rot(k) for k in rad])
    x=np.broadcast_to(flat,(len(rad),)+flat.shape)
    A=np.concatenate((x,-.5*np.abs(x@axes),np.broadcast_to(np.minimum(dot,0.)[None,:,None],x.shape[:2]+(1,))),axis=2)
    loss=A.transpose(0,2,1)
    # Small batched normal equations find yaw seeds, nonlinear polishing follows.
    try:p=np.linalg.solve(loss@A+np.eye(5)*1.e-8,(loss@rhs)[:,:,None])[:,:,0]
    except np.linalg.LinAlgError as e:raise ValueError("tangent_rank") from e
    z=p[:,:2]@basis[2]+n[2]*(p[:,4]*.5-b)
    ok=(np.min(p[:,2:],axis=1)>3.)&(p[:,4]<b-3.)&(z>120.)&(z<12000.)
    cost=np.sqrt(np.mean(((A@p[:,:,None])[:,:,0]-rhs)**2,axis=1))/np.maximum(z,1.)
    cost[~ok]=np.inf
    if not np.isfinite(cost).any():raise ValueError("unresolved_3d_extents")
    j=int(cost.argmin())
    seed=np.r_[p[j,:2],rad[j],p[j,2:]]
    # This final stage minimizes image pixels, not distances to the camera origin.
    def evaluate(q,jac=False):
        residual=[]
        for eye in range(2):
            uv,d=project_jacobian(q,*scene,eye)
            tex=(uv+[0.,eye*dy])@dirs.T
            ids=tex.argmin(axis=0)
            if jac:residual.append(np.einsum("ij,ijk->ik",dirs,d[ids]))
            else:residual.append(tex[ids,np.arange(len(ids))]-target[eye])
        return np.concatenate(residual)
    sol=least_squares(evaluate,seed,jac=lambda q:evaluate(q,True),loss="soft_l1",f_scale=.5,
                      x_scale="jac",max_nfev=40,bounds=([-np.inf]*3+[3.]*3,[np.inf]*5+[b-3.]))
    if not sol.success or min(sol.x[3:])<=3.:raise ValueError("no_stable_pose")
    return sol.x,dict(rms_px=float(np.sqrt(np.mean(sol.fun**2))),maximum_px=float(np.max(abs(sol.fun))),
                      spread=float(np.linalg.cond(sol.jac@np.diag([1.,1.,1./max(sol.x[3:]),1.,1.,1.]))))


def initialize(images,q6,conf,cam,observed=None):
    scene,noise=base(q6,conf,cam,observed)
    edges=contours(images,q6,conf,scene,noise)
    start,fit=dimensions(edges,scene)
    new,desk=register(images,q6,conf,scene,start,noise)
    q,info=dimensions(edges,new,desk["shift_y_px"])
    return q,new,dict(support=desk,noise=noise,tangent=info,initial=fit)

