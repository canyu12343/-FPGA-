"""Fixed-rig cold start. No dimensions, labels, tracking or depth generation.

Find simultaneous image changes against the empty exposure. Two analytic
initializers use either the stereo envelope alone or both its tangent planes
and current, independent Q6 rays. Each candidate is then re-measured.
"""
import time
import numpy as np
import cv2
from scipy.optimize import least_squares
from tangent_cuboid_v9 import supports,dimensions
from silhouette_seed_v10 import bounds
from geometry_v10 import empty_support,desk_pose
from .panels import need
from . import measure as m,reference,current_shape,direct_box,table_native

METHODS=("outline","envelope","rays")


def rank(poses,table,directions,observed,dy,sample,sd):
    """All yaw choices simultaneously, with the same residuals as Consensus."""
    n,b,basis,(fx,fy,cx,cy,B,dc)=table
    need(len(poses)>0,"unresolved_3d_extents")
    uv,dot,fb,height,d=sample
    count=len(poses)
    c,s=np.cos(poses[:,2]),np.sin(poses[:,2])
    R=np.stack([c,-s,s,c],axis=-1).reshape(-1,2,2)
    corners=np.array([[-1,-1],[-1,1],[1,-1],[1,1]],float)*.5
    xy=poses[:,None,:2]+(corners*poses[:,None,3:5])@R.transpose(0,2,1)
    raw=xy@basis.T-b*n
    v=np.concatenate([raw,raw+poses[:,None,5:]*n],axis=1)
    ok=np.all(v[:,:,2]>0.,axis=1)
    v0=v[:,:,:2]*[fx,fy]/np.maximum(v[:,:,2:],1.)+[cx,cy]
    v1=v0+np.stack((-dc-fb/np.maximum(v[:,:,2],1.),np.full((count,8),dy)),axis=2)
    def rho(x):return np.hypot(.58,x)-.58
    cost=sum(rho((a@directions.T).min(axis=1)-bnd).sum(1)
             for a,bnd in zip((v0,v1),observed,strict=True))
    # Ray / cuboid intersection in table coordinates, only where the near
    # half-space actually faces the left optical centre.
    z=-(fb/(height-poses[:,5:]))*dot[None,:]
    center=np.einsum("ni,nij->nj",poses[:,:2],R)
    ray=uv@R
    for j in range(2):
        mid=center[:,j]
        dist=mid-.5*np.copysign(poses[:,3+j],mid)
        valid=mid*dist>0.
        z[valid]=np.minimum(z[valid],fb*ray[valid,:,j]/dist[valid,None])
    w=.55*np.sqrt(len(directions)/len(d))
    cost+=rho(3.*w*np.tanh((z-d)/(3.*max(.075,sd)))).sum(axis=1)
    return np.where(ok,cost/(2*len(directions)+len(d)),np.inf)


def combined(sides,setup,q,c):
    sc=setup.table
    dy,sd=setup.y,setup.noise
    dirs,planes,target=supports(sides,sc[-1],dy)
    sample=desk_pose.samples(q,c,sides[0],sc,sd)
    fun=desk_pose.Consensus(sc,dirs,target,dy,sample,sd)
    starts=desk_pose.starters(dirs,planes,sc)
    scores=rank(starts,sc,dirs,target,dy,sample,sd)
    selected=[]
    for i in np.argsort(scores):
        if not np.isfinite(scores[i]):break
        p=starts[i]
        if all(abs(np.sin(2.*(p[2]-v[2])))>.29 or abs(p[5]-v[5])>.22*max(p[5],v[5]) for v in selected):
            selected.append(p)
        if len(selected)>=3:break
    best=[]
    for p in selected:
        try:
            sol=least_squares(fun.value,p,jac=fun.jac,loss="soft_l1",f_scale=.58,x_scale="jac",
                max_nfev=36,bounds=([-np.inf]*3+[3.]*3,[np.inf]*5+[sc[1]-3.]))
        except m.NUMERIC:continue
        if sol.success:
            rms=np.sqrt(np.mean(sol.fun[:2*len(dirs)]**2))
            if rms<3.:best.append((fun.score(sol.x),sol.x))
    need(best,"ambiguous_envelope")
    return min(best,key=lambda a:a[0])[1]


def locate(setup,data):
    checks=setup.check(data)
    objects=[empty_support.shapes(u,eye[0],eye[3]) for u,eye in zip(data[:2],checks,strict=True)]
    need(all(objects),"no_closed_foreground")
    matched=empty_support.link(objects,*data[2:],setup.table,setup.noise)
    return checks,matched


def guess(setup,data,checks,matched,method):
    need(method in METHODS,"unknown_method")
    sides=matched
    if method!="outline":
        sides=[desk_pose.section(a,b[0],bounds(k["path"]),b[3])
               for a,b,k in zip(data[:2],checks,matched,strict=True)]
    if method=="rays":p=combined(sides,setup,*data[2:])
    else:
        p,report=dimensions(sides,setup.table,setup.y)
        need(report["rms_px"]<3.,"ambiguous_envelope")
    return reference.box(p,setup.table,setup.cam)


def front(data,box,checks,setup):
    """Spread of material on projected interiors. No stored material classes."""
    pairs=[]
    for e,(image,eye,side) in enumerate(zip(data[:2],checks,("left","right"),strict=True)):
        poly=cv2.convexHull(np.rint(box[side]).astype("i"))
        x,y,w,h=cv2.boundingRect(poly)
        field=np.zeros((h,w),"u1")
        cv2.fillConvexPoly(field,poly-np.array([x,y],"i"),1)
        interior=cv2.erode(field,np.ones((7,7),"u1"),borderValue=0)>0
        patch=image[y:y+h,x:x+w]
        need(interior.sum()>=20,"unconfirmed_region")
        # Estimate local variation over a strip, without coupling the mean
        # levels of multiple faces or the texture of the rest of the scene.
        low=cv2.GaussianBlur(patch.astype("f"),(9,9),2.)
        v=(patch-low)[interior]
        sigma=1.4826*float(np.median(abs(v-np.median(v))))
        noise=max(2.15,eye[3])
        pairs.append((*eye[:3],1.,noise,max(sigma,noise),e*setup.y))
    return pairs


def estimate(setup,data,method):
    need(table_native.LIB is not None,"native_required")
    checks,match=locate(setup,data)
    model=guess(setup,data,checks,match,method)
    frame=direct_box.Frame(model,setup.cam)
    cal=front(data,model,checks,setup)
    profiles=[table_native.Profile(*p[3:6]) for p in cal]
    value=current_shape.optimize(data,frame,np.zeros(6),cal,profiles)
    return dict(value,method=method,initial=model,spread=[p[5] for p in cal])


def read(setup,geom,f,method):
    t=time.perf_counter()
    data=setup.read(geom,f)
    item=estimate(setup,data,method)
    return dict(item,frame=m.identity(f),empty=setup.origin,ms=(time.perf_counter()-t)*1.e3)
