"""Paired straight edge localisation for a candidate rectangular parcel.

A translation and rotation are estimated per straight segment. A bank of
endpoint shifts competes in the two eyes jointly. The final step positions
are read in each eye, preserving parallax. No segmentation labels.
"""
import numpy as np
import cv2
from ..panels import need
from ..joint import lines


def paired(eyes,vertices,cam,radius=5.):
    pairs=np.asarray(lines.visible(vertices,cam),int)
    edges=pairs[:,:2]
    uv=lines.projection(vertices,cam)
    first=uv[:,edges[:,0]]
    vectors=uv[:,edges[:,1]]-first
    widths=np.linalg.norm(vectors,axis=-1)
    tangent=vectors/np.maximum(.01,widths[...,None])
    normal=tangent[...,[1,0]]*[-1.,1.]
    length=widths.min(0)
    # The same location in 3D may have a different fractional image arc length.
    s=np.linspace(.065,.935,48)
    world=vertices[edges[:,0],None]*(1.-s[:,None])+vertices[edges[:,1],None]*s[:,None]
    center=lines.projection(world,cam)
    offsets=.25*np.arange(-int(radius*4)-6,int(radius*4)+7)
    coords=center[:,:,:,None,:]+normal[:,:,None,None,:]*offsets[:,None]
    h,w=eyes[0].shape
    valid=np.all((coords >= 2.) & (coords < [w-3.,h-3.]),axis=(0,3,4))&(length[:,None]>=9.)
    for i,a in enumerate(edges):
        near=np.flatnonzero(abs(normal[0]@normal[0,i])>.94)
        for k in near[near!=i]:
            rel=center[:,i]-first[:,k,None]
            along=np.sum(tangent[:,k,None]*rel,axis=-1)
            dist=abs(np.sum(normal[:,k,None]*rel,axis=-1))
            valid[i]&=~((along>0.)&(along<widths[:,k,None])&(dist<3.)).any(0)
    def feature(g,xy):
        z=cv2.GaussianBlur(np.asarray(g,"f"),(5,5),.81)
        pair=cv2.merge((cv2.Sobel(z,-1,1,0,scale=.125),cv2.Sobel(z,-1,0,1,scale=.125)))
        warp=xy.reshape(-1,len(offsets),2).astype("f")
        return cv2.remap(pair,warp,None,cv2.INTER_LINEAR).reshape(xy.shape)
    image=np.stack([feature(g,xy) for g,xy in zip(eyes,coords,strict=True)])
    along=np.einsum("veptk,vek->vept",image,tangent)
    across=np.einsum("veptk,vek->vept",image,normal)
    response=across/np.sqrt(10.**2+across**2+3.*along**2)
    agree=response[0]*response[1]
    joint=(np.sign(response[0])*np.sqrt(np.maximum(0.,agree)))*valid[...,None]
    # The two end offsets index a line in the local tangent/normal coordinates.
    grid=np.arange(-radius,radius+.1,.5)
    a,b=np.meshgrid(grid,grid)
    search=(1.-s)*a.reshape(-1,1)+s*b.reshape(-1,1)
    bins=np.rint((search-offsets[0])*4).astype(int)
    hypotheses=joint[:,np.arange(len(s)),bins]
    score=np.mean(hypotheses,axis=-1)
    penalty=np.exp(-.5*((a*a+b*b)*.5/(.90*radius)**2+((a-b)/3.)**2)).ravel()
    winner=(abs(score)*penalty).argmax(1)
    polarity=np.sign(score[np.arange(len(edges)),winner])
    guess=search[winner]
    # Locate each subpixel gradient peak with a short symmetric centroid,
    # while suppressing a neighbouring edge that competes for the same ray.
    oriented=polarity[None,:,None,None]*across
    observed=polarity[None,:,None,None]*response
    near=abs(offsets-guess[...,None])<1.65
    pick=np.argmax(np.where(near[None],observed,-1.),axis=3)
    y=np.take_along_axis(observed,pick[...,None],axis=-1)[...,0]
    candidate=offsets[pick]
    strong=(y.min(0)>.24)&valid
    window=abs(offsets-candidate[...,None])<=1.25
    e=np.maximum(oriented,0.)**2*window
    offset=(e@offsets)/np.maximum(1.e-8,e.sum(-1))
    strong &= (abs(offset[0]-offset[1])<=1.15)&(abs(offset-guess).max(0)<1.35)
    mass=np.sqrt(np.maximum(0.,y.prod(0)))*strong
    t=np.c_[1.-s,s]
    design=np.einsum("ej,ji,jk->eik",mass,t,t)
    span=np.linalg.eigvalsh(design)[:,0]
    keep=(span>.65)&(strong.sum(1)>=14)
    need(keep.sum()>=3,"few_paired_edges")
    a,b=np.nonzero(strong & keep[:,None])
    target=center[:,a,b]+offset[:,a,b,None]*normal[:,a]
    # Bound the precision of a whole line even where hundreds of sensor
    # pixels would otherwise overweight a rounded or folded box rim.
    outer=pairs[:,2].astype(bool)
    uncertainty=np.where(outer,.48,.72)
    slots=np.clip(length/9.,1.,15.)
    weight=np.maximum(.16,mass[a,b])
    sigma=uncertainty[a]*np.sqrt(len(s)/(slots[a]*weight))
    return lines.Lines(edges[a],target,sigma,mass.mean(1),outer,strong.mean(1))
