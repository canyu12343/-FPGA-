"""Incremental pose or shape registration using measured binocular surface evidence.

The key frame contributes localized edge descriptors. Its dimensions are
explicitly inherited in rigid mode. Registration alone never counts as a
new physical measurement. No images are written and no geometry is tiled
onto a different frame when edge or depth evidence is missing.
"""
import numpy as np
import cv2
from .direct_box import Frame,EDGES,AXES,SIGNS,T,depth
from . import measure as m
from .panels import need

SUPPORT=np.arange(-4.,5.)
POSITIONS=np.arange(-12.,13.)


def probes(data,x,steps):
    uv=x["uv"]
    near=(x["sides"][:,None,:]==SIGNS)&~AXES
    pair=uv[:,EDGES]
    vec=pair[:,:,1]-pair[:,:,0]
    length=np.linalg.norm(vec,axis=2)
    normals=vec[:,:,::-1]*[1.,-1.]/np.maximum(.5,length[:,:,None])
    pos=pair[:,:,0,None,:]+T[:,None]*vec[:,:,None,:]
    grid=pos[:,:,:,None,:]+normals[:,:,None,None,:]*steps[:,None]
    limit=np.asarray(data[0].shape[::-1])-1.
    valid=((grid[...,0,:]>=1.)&(grid[...,0,:]<limit)&(grid[...,-1,:]>=1.)&(grid[...,-1,:]<limit)).all(-1)
    visible=near.any(2)&(length>=7.)
    mask=valid&visible[:,:,None]
    coords=grid.astype("f").reshape(2,-1,len(steps),2)
    luma=np.stack([cv2.remap(a,g,None,cv2.INTER_LINEAR,borderMode=cv2.BORDER_REPLICATE)
           for a,g in zip(data[:2],coords,strict=True)]).reshape(2,12,len(T),-1).astype(float)
    return luma,mask,near,normals,length


def derivatives(x,normals):
    ends=np.take(x["d"],EDGES,axis=1)
    d=np.einsum("abk,abckj->abcj",normals,ends)
    return d[:,:,0,None,:]*(1.-T[:,None])+d[:,:,1,None,:]*T[:,None]


def check_depth(current,x,frame):
    _,_,_,proof=depth(current,x,frame)
    need(proof["n"]>=12 and proof["relative"]>=.6 and proof["median_px"]<.55,"no_raw_support")
    return proof


def descriptor(raw):
    # Differentiate along the edge normal. Keep radiometry as a
    # separate term so a similarly shaped edge from another surface
    # does not suffice. No pixel coordinates are matched across eyes.
    level=raw.mean(-1,keepdims=True)
    v=raw-level
    power=np.sum(v*v,axis=-1)
    return v,level[...,0],power


class Anchor:
    def __init__(self,box,cam,data):
        self.frame=Frame(box,cam)
        self.shape=data[0].shape
        self.camera=dict(cam)
        x=self.frame.project(np.zeros(6))
        self.home=x["uv"]
        raw,mask,self.visible,_,_=probes(data,x,SUPPORT)
        self.delta,self.level,self.power=descriptor(raw)
        self.active=mask&(self.power>=9*4.**2)
        need((self.active.sum(2)>=8).sum(1).min()>=4,"insufficient_edges")
        self.proof=check_depth(data,x,self.frame)

    def compare(self,data,x,reach):
        steps=POSITIONS[8-reach:17+reach]
        sample,valid,vis,normals,length=probes(data,x,steps)
        good=valid&self.active&(vis==self.visible).all(-1)[:,:,None]
        i=np.nonzero(good)
        need(len(i[0])>=36,"no_correspondences")
        target=self.delta[i]
        level=self.level[i]
        energy=self.power[i]
        raw=sample[i]
        blocks=np.lib.stride_tricks.sliding_window_view(raw,9,axis=1)
        # Search for matching strips, then take one subpixel least
        # squares step on the locally centered intensities.
        dot=np.einsum("mij,mj->mi",blocks,target)
        a0=np.cumsum(np.pad(raw,((0,0),(1,0))),axis=1)
        a1=np.cumsum(np.pad(raw*raw,((0,0),(1,0))),axis=1)
        s=a0[:,9:]-a0[:,:-9]
        e=a1[:,9:]-a1[:,:-9]-s*s/9.
        pairs=energy[:,None]+e
        score=2.*dot/np.maximum(pairs,1.)-.25*((level[:,None]-s/9.)/32.)**2
        best=score.argmax(1)
        j=np.arange(len(best))
        signal=score[j,best]
        chosen=blocks[j,best]
        slope=.5*(chosen[:,2:]-chosen[:,:-2])
        slope-=slope.mean(1,keepdims=True)
        diff=target[:,1:-1]-chosen[:,1:-1]
        frac=np.sum(slope*diff,axis=1)/np.maximum(1.,np.sum(slope**2,axis=1))
        residual=best-reach+np.clip(frac,-.7,.7)
        near=vis.sum(2)[i[0],i[1]]
        scale=np.minimum(length[i[0],i[1]]/len(T),1.)
        weight=(signal>.65)*np.clip(signal,0.,1.)**2*scale*np.where(near==1,1.,.5)
        jac=derivatives(x,normals)[i]
        line=i[0]*12+i[1]
        counts=np.bincount(line[weight>0.],minlength=24).reshape(2,12)
        need((counts>=6).sum(1).min()>=4,"missing_stereo_edges")
        return jac,residual,weight,line

    def locate(self,data,initial=None,mode="pose",iterations=6):
        need(data[0].shape==self.shape and mode in ("pose","free"),"frame_geometry")
        p=np.zeros(6) if initial is None else np.array(initial,float,copy=True)
        need(p.shape==(6,) and np.isfinite(p).all(),"bad_initial")
        axes=3 if mode=="pose" else 6
        if axes==3:p[3:]=0.
        start=self.frame.project(p)["uv"]
        for j in range(iterations+1):
            x=self.frame.project(p)
            uv=x["uv"]
            need((uv>=6.).all() and (uv<np.array(self.shape[::-1])-7).all(),"clipped_stereo")
            need(np.linalg.norm(uv-start,axis=2).max()<=12.,"lost_track")
            J,r,w,ids=self.compare(data,x,8 if j==0 else 4)
            A=J[:,:axes]
            step=np.zeros(axes)
            for _ in range(3):
                err=r-A@step
                weights=w/np.hypot(1.,err/(1. if j==0 else .5))
                M=A.T*weights
                N=M@A
                need(np.linalg.cond(N)<1.e7,"singular")
                step=np.linalg.solve(N,M@r)
            movement=float(np.linalg.norm(x["d"][...,:axes]@step,axis=2).max())
            if movement<=.07:break
            need(j<iterations,"not_converged")
            p[:axes]+=step/max(1.,movement/5.)
        proof=check_depth(data,x,self.frame)
        hit=(abs(r)<.85)&(w>0.)
        count=np.bincount(ids[hit],minlength=24).reshape(2,12)
        n=(count>=6).sum(1)
        fraction=hit.sum()/self.active.sum()
        need(n.min()>=4 and fraction>=.40,"inconsistent_motion")
        d=x["dims"]
        box=m.geometry(d[[1,2,0]],x["points"],self.camera,x["center"],self.shape[::-1])
        return dict(box=box,steps=j+1,inherited_dimensions=(mode=="pose"),p=p.tolist(),
                 label=mode,verified_lines=n.tolist(),fraction=float(fraction),depth=proof,
                 residual_px=float(np.median(abs(r[w>0]))),accuracy_verified=False)
