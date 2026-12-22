"""Sparse optical integration after a new, independent six-parameter edge fit.

Only the measured desk, optics and texture covariance travel between frames.
The camera never sees a template of the desired dimensions. Every pose starts
at the measured corners of this exposure, with its own three free spans.
"""
import numpy as np
import cv2
from visible_faces_v9 import panels
from rigid_kernels_v9 import project_jacobian
from . import measure as m,reference,table_native,radiometry
from .panels import need

METHODS={"short":(5,2),"spaced":(9,4),"rich":(18,6)}


def coordinates(box,sc,cam):
    c=np.asarray(box["corners"])
    h,u,v=c[[1,2,4]]-c[0]
    size=np.linalg.norm([u,v,h],axis=1)
    basis=sc[2]
    direction=u@basis
    p=np.r_[c.mean(0)@basis,np.arctan2(direction[1],direction[0]),size]
    trial=reference.box(p,sc,cam)
    need(np.abs(c-trial["corners"]).max()<.01,"detached_pose")
    return p


def segments(faces):
    lines={}
    for face in faces:
        for a,b in zip(face,np.roll(face,1),strict=True):
            lines[tuple(sorted((int(a),int(b))))]=True
    return np.array(list(lines))


def rays(uv,faces,limit):
    a,b=uv[segments(faces).T]
    d=b-a
    major=np.argmax(abs(d),axis=1)
    delta=d[np.arange(len(d)),major]
    lo=np.minimum(a,b)[np.arange(len(d)),major]
    hi=lo+abs(delta)
    first=np.ceil(lo+.5)
    lengths=np.maximum(0,(np.ceil(hi-.5)-first).astype(int))
    qty=np.minimum(limit,lengths)
    group=np.repeat(np.arange(len(a)),qty)
    need(len(group)>=15,"short_contour")
    # Each stripe follows the sampling axis of the image sensor. Distinct
    # integer rows/columns are selected even for short edges at long range.
    k=np.arange(len(group))-np.repeat(np.cumsum(qty)-qty,qty)
    index=first[group]+np.floor((k+.5)*lengths[group]/qty[group])
    ax=major[group]
    base=a[group]
    mid=(index-base[np.arange(len(ax)),ax])/delta[group]
    centers=np.rint(base+mid[:,None]*d[group]).astype("i")
    xy=centers[:,None,:]+np.eye(2,dtype="i")[1-ax][:,None,:]*np.arange(-4,5)[:,None]
    return xy.reshape(-1,2).T,ax,np.unique(group,return_inverse=True)[1]


class View:
    def __init__(self,eye,params,cal):
        self.eye=eye
        self.back,self.dx,self.dy,sigma,noise,texture,self.delta=cal
        self.sigma=noise
        self.tau=texture**2
        self.rho=np.asarray(params["rho"])
        need(.38<sigma<1.95 and self.rho.shape==(2,) and np.all(self.rho>=0.) and
             np.all(self.rho<=1.),"invalid_optics")
        offsets=np.arange(9)
        self.K=self.tau*self.rho[:,None,None]**((offsets[:,None]-offsets)**2)

    def bind(self,image,uv,faces,cap):
        v=uv+[0.,self.delta]
        need(np.min(v)>=6. and np.max(v-image.shape[::-1])< -7. and image.shape==self.back.shape,
             "clipped_stereo")
        (x,y),axis,group=rays(v,faces,cap)
        k=len(faces)
        means=np.rint(v[np.asarray(faces)].mean(1)).astype("i")
        # Each prior is centred at the current, observed panel. The common
        # slopes and absolute radiances are profiled anew by the kernel.
        mu=np.r_[image[means[:,1],means[:,0]],0.,0.]
        scale=np.maximum(1.,np.ptp(uv,axis=0))
        back=self.back[y,x]
        pts=np.column_stack((x,y-self.delta))
        o=dict(faces=faces,pts=pts,background=back,slopes=np.column_stack((self.dx[y,x],self.dy[y,x])),
            ids=np.arange(len(x)).reshape(-1,9),group=group,relative=(pts-uv.mean(0))/scale,
            tau=self.tau,rho=self.rho,sigma=self.sigma,mean=mu,
            prior=np.diag(np.r_[np.full(k,1./35**2),1./7**2,1./7**2]),
            obs=(image[y,x].astype(float)-back).reshape(-1,9),
            K=np.broadcast_to(self.K[1-axis],(k,len(axis),9,9)))
        return radiometry.Strips(o)


class Polish:
    def __init__(self,scene,cam,blur,eyes,cal):
        self.scene=scene
        self.cam=cam
        self.blur=float(blur)
        self.views=[View(i,obs,k) for i,(obs,k) in enumerate(zip(eyes,cal,strict=True))]
        need(len(self.views)==2 and .38<self.blur<1.95 and radiometry.LIB is not None,
             "invalid_optics")

    @classmethod
    def fixed(cls,observation,live,cam):
        item,pack=observation
        _,rec,_,fit=pack
        stats=fit["stats"]
        need(item.get("standalone") and stats["converged"],"unverified_start")
        return cls(reference.unpack(rec["table"]),cam,stats["blur"],stats["eyes"],live.cal)

    def improve(self,data,input_fit,method):
        need(method in METHODS,"unknown_method")
        need(input_fit.get("inherited_dimensions") is False and
             input_fit.get("accuracy_verified") is False and not input_fit.get("pooled") and
             input_fit["depth_proof"]["cells"]>=4,"missing_fresh_fit")
        cap,iters=METHODS[method]
        p=coordinates(input_fit["box"],self.scene,self.cam)
        starts=[panels(p,*self.scene,e) for e in range(2)]
        eyes=[a.bind(data[e],*start,cap) for e,(a,start) in enumerate(zip(self.views,starts,strict=True))]
        step_mm=np.mean(np.array(input_fit["box"]["corners"])[:,2])/self.cam["fx"]
        scale=np.array([1.,1.,1./max(p[3:]),1.,1.,1.])*step_mm
        previous=None
        best=None
        total=0.
        for step in range(iters+1):
            H=np.zeros((6,6))
            g=np.zeros(6)
            cost=0.
            v=np.r_[p,self.blur]
            maximum=0.
            for e,((home,faces),eye) in enumerate(zip(starts,eyes,strict=True)):
                uv,now=panels(p,*self.scene,e)
                maximum=max(maximum,float(np.max(np.linalg.norm(uv-home,axis=1))))
                need(maximum<=2. and np.array_equal(now,faces),"changed_visibility")
                res=eye.lines(v,self.scene,e)
                cost+=res["loss"]
                g+=res["g"][:6]
                H+=res["H"][:6,:6]
            if previous is not None and cost>=previous:break
            if step==0:total=cost
            previous=cost
            M=H*scale[:,None]*scale
            need(np.linalg.cond(M)<1.e7,"ill_conditioned")
            delta=-np.linalg.solve(M+.005*np.diag(M.diagonal()),scale*g)*scale
            J=project_jacobian(p,*self.scene,0)[1]
            norm=float(np.max(np.linalg.norm(J@delta,axis=1)))
            need(np.isfinite(norm),"nonfinite_update")
            best=p.copy(),step,norm,maximum
            if norm<.005 or step>=iters:break
            p=p+delta/max(1.,norm/.65)
        need(best is not None and best[1]>0 and best[2]<.1,"unstable_polish")
        p,count,final,change=best
        model=reference.box(p,self.scene,self.cam)
        evidence=table_native.witness(model,data,self.cam)
        return dict(box=model,steps=count,change_px=change,remaining_px=final,
            depth_proof=evidence,improved=total-previous,
            inherited_dimensions=False,accuracy_verified=False,method=method)
