"""First-order registration of face orientation about a measured footprint.

A perturbed normal must still intersect the same desk anchor, and has two
angular degrees of freedom. No shift in depth origin can be disguised as a
tilt. This is a candidate experiment, not a calibration replacement.
"""
import numpy as np
import cv2
from silhouette_v71 import rot,VERTICES
from panel_pose_v9 import integral,samples
from visible_faces_v9 import panels


def project(v,center,scene,eye):
    n,b,basis,cam=scene
    fx,fy,cx,cy,B,dcx=cam
    anchor=basis@center-b*n
    R,derivative=cv2.Rodrigues(basis@v[6:8])
    dr=(basis.T@derivative).reshape(2,3,3)
    axis=basis@rot(v[2])
    local=VERTICES[:,:2]*v[3:5]
    xyz0=(basis@(v[:2]-center)+local@axis.T)+VERTICES[:,2:]*v[5]*n
    xyz=xyz0@R.T+anchor
    xyz[:,0]-=eye*B
    if np.min(xyz[:,2])<20.:raise ValueError("behind")
    j=np.empty((8,3,8))
    j[:,:,:2]=R@basis
    j[:,:,2]=(local[:,0:1]*axis[:,1]-local[:,1:2]*axis[:,0])@R.T
    j[:,:,3]=VERTICES[:,0:1]*(R@axis[:,0])
    j[:,:,4]=VERTICES[:,1:2]*(R@axis[:,1])
    j[:,:,5]=VERTICES[:,2:]*(R@n)
    for i in (0,1):j[:,:,6+i]=xyz0@dr[i].T
    xy=xyz[:,:2]/xyz[:,2:]
    z=xyz[:,2:]
    return xy*[fx,fy]+[cx-eye*dcx,cy],(j[:,:2]-xy[:,:,None]*j[:,2:3])*([fx,fy]/z)[:,:,None]


def standard(v,center,scene):
    n,b,basis,cam=scene
    anchor=basis@center-b*n
    R,_=cv2.Rodrigues(basis@v[6:8])
    normal=R@n
    distance=-normal@anchor
    x=np.cross(normal,[1.,0.,0.])
    x/=np.linalg.norm(x)
    U=np.column_stack((x,np.cross(normal,x)))
    XY=U.T@(anchor+R@basis@(v[:2]-center))
    dx,dy=U.T@R@basis@rot(v[2])[:,0]
    q=np.r_[XY,np.arctan2(dy,dx),v[3:6]]
    return q,(normal,distance,U,cam)


def objective(obs,v,center,scene,e):
    uv,jac=project(v,center,scene,e)
    y=obs["offset"].copy()
    var=np.full(len(y),2.25)
    j=np.zeros((len(y),len(v)))
    dj=j.copy()
    bg=np.ones(len(y));bgj=j.copy()
    for i,p in enumerate(obs["polys"]):
        a,g=integral(obs["points"],uv[p],jac[p],v[-1])
        mu=obs["radiance"][i]
        s=obs["variance"][i]
        y-=a*mu
        var+=s*a*a
        j+=g*mu[:,None]
        dj+=g*(a*s)[:,None]
        bg-=a
        bgj-=g
    var+=obs["desk_var"]*bg*bg
    dj+=obs["desk_var"]*bgj*bg[:,None]
    dens=y*y/var
    w=6./(var*(5.+dens))
    cost=float(.5*np.log(var).sum()+3*np.log1p(.2*dens).sum())
    scores=-j*(y*w)[:,None]+dj*((1.-y*y*w)/var)[:,None]
    info=(j.T*np.minimum(w,1./var))@j+2.*(dj.T/(var*var))@dj
    return cost,scores,info


def refine(images,start,scene,desk,initial):
    n,b,basis,cam=scene
    depth=(basis@start[:2]+n*(start[-1]*.5-b))[2]
    px=depth/cam[0]
    shift=desk["shift_y_px"]
    # The agreement between two desk estimators supplies an angular scale.
    # A small value makes the result converge to the constrained solver.
    std=np.deg2rad(max(desk.get("sigma_angle_deg",0.),desk["movement_deg"]))
    if not np.isfinite(std) or std<=1.e-9 or std>np.deg2rad(1.5):raise ValueError("uncertain_plane")
    data=[samples(im,start,scene,e,shift) for e,im in enumerate(images)]
    center=start[:2]
    scale=np.r_[px,px,px/max(start[3:]),px,px,px,std,std,.22]
    v0=np.r_[start,0.,0.,initial["blur"]]
    prior=np.diag([0.]*6+[1.,1.,1.])
    def evaluate(x):
        v=v0+x*scale
        if min(v[3:6])<=3 or v[5]>=b-3 or not .42<v[8]<1.65 or np.linalg.norm(v[6:8])>.035:
            raise ValueError("geometry_bounds")
        items=[objective(data[e],v,center,scene,e) for e in (0,1)]
        loss=sum(k[0] for k in items)/4+.5*x@prior@x
        gradient=scale*sum(k[1].sum(0) for k in items)/4+prior@x
        curvature=np.outer(scale,scale)*sum(k[2] for k in items)/4+prior
        return loss,gradient,curvature,items
    x=np.zeros(9)
    loss,g,H,d=evaluate(x)
    initial_cost=np.array([t[0] for t in d])
    mu=.01
    for it in range(25):
        step=-np.linalg.solve(H+mu*np.diag(np.maximum(np.diag(H),1.e-4)),g)
        if max(abs(step))<.001 and mu<.5:break
        if max(abs(step))>1.5:step*=1.5/max(abs(step))
        try:val,gradient,h,items=evaluate(x+step)
        except ValueError:
            mu*=4
            continue
        if val>=loss:
            mu*=4
            continue
        x+=step
        loss,g,H,d=val,gradient,h,items
        mu=max(1.e-5,mu*.25)
    else:raise ValueError("tilt_not_converged")
    v=v0+scale*x
    if np.linalg.norm(x[6:8])>3. or not .46<v[-1]<1.6:raise ValueError("unsupported_tilt")
    q,new=standard(v,center,scene)
    physical=np.diag(scale)
    cov=physical@np.linalg.inv(H)@physical
    S=prior.copy()
    for e,a in enumerate(data):
        uv,faces=panels(q,*new,e)
        if len(faces)!=len(a["polys"]) or any(not np.array_equal(p,r) for p,r in zip(faces,a["polys"])):
            raise ValueError("occlusion_change")
        if not np.allclose(project(v,center,scene,e)[0],uv,atol=1.e-6,rtol=0.):raise ValueError("rotation_identity")
        uv+=[0.,e*shift]
        if np.any(uv<3) or np.any(uv>np.array(images[e].shape[::-1])-4):raise ValueError("clipped_facet")
        blocks=a["blocks"]
        cl=np.zeros((int(blocks.max())+1,9))
        np.add.at(cl,blocks,d[e][1]*scale)
        S+=cl.T@cl/16.
    inv=np.linalg.inv(H)
    robust=physical@inv@S@inv@physical
    jac=np.zeros((4,9))
    for i,a in enumerate([3,4,5] if q[3]>=q[4] else [4,3,5]):jac[i,a]=1./q[a]
    jac[3]=jac[:3].sum(0)
    var=np.maximum(np.diag(jac@cov@jac.T),np.diag(jac@robust@jac.T))
    if not np.isfinite(var).all() or var.min()<=0:raise ValueError("ambiguous_pose")
    return q,new,dict(blur=float(v[8]),angle_deg=float(np.degrees(np.linalg.norm(v[6:8]))),
            gains=(initial_cost-np.array([t[0] for t in d])).tolist(),steps=it+1,
            conditional_sigma_pct=(100.*np.sqrt(var)).tolist(),change=x.tolist())
