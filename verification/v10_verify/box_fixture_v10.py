"""Procedural cuboids. Independent pinhole ray/slab intersection, no camera or datasets."""
import numpy as np
from box_station_v10 import cv2,bf

def pose(yaw=-35,pitch=0.,roll=3.):
    a,b,c=np.deg2rad([yaw,pitch,roll])
    x,y,z=np.cos([a,b,c])
    i,j,k=np.sin([a,b,c])
    return (np.array([[z,-k,0],[k,z,0],[0,0,1]])@
            np.array([[x,0,i],[0,1,0],[-i,0,x]])@
            np.array([[1,0,0],[0,y,-j],[0,j,y]]))

def rays(uv,f=594.):
    return np.stack([(uv[:,0]-320)/f,(uv[:,1]-240)/f,np.ones(len(uv))],1)

def intersect(uv,origin,R,C,sz,f=594.):
    D=rays(uv,f)@R
    t=(origin-C)@R
    D=np.where(abs(D)<1e-10,1e-10,D)
    A=(-sz*.5-t)/D;B=(sz*.5-t)/D
    a=np.minimum(A,B);b=np.maximum(A,B)
    near=a.max(1)
    valid=(near>0)&(near<b.min(1))
    face=np.argmax(a,1)
    return near,valid,face
def mesh(step,w=640,h=480,offset=0):
    y,x=np.mgrid[:h:step,:w:step];return np.column_stack([x.ravel(),y.ravel()])+offset,x.shape

def render(yaw=-32,pitch=-2,roll=2,whd=(5.7,3.1,2.75),center=(0.,0.,16.5),
           valid=.72,sigma=.12,seed=9,occlude=False,front_only=False,f=594.,empty=False):
    R=pose(yaw,pitch,roll);sz=np.array(whd)
    C=np.array(center)+.5*sz[2]*R[:,2]
    uv,shape=mesh(3)
    z,vis,faces=intersect(uv,[0.,0.,0.],R,C,sz,f)
    if front_only:vis&=faces==2
    gen=np.random.default_rng(seed)
    use=vis&(gen.random(len(vis))<valid)
    if occlude:use&=~((uv[:,0]>255)&(uv[:,0]<338)&(uv[:,1]>198))
    d=f/np.maximum(z[use],1e-8)
    obs=uv[use].astype(float)
    obs[:,0]-=d
    z2,vis2,_=intersect(obs,[1.,0.,0.],R,C,sz,f)
    q=np.zeros(len(z),dtype='<u2')
    q[use]=np.where(vis2&(abs(z2-z[use])<.01)&(obs[:,0]>=1)&(d<95),
        np.clip(np.rint((d+gen.normal(0,sigma,len(d)))*64),1,6143),0).astype('<u2')
    pair=[]
    UV,Vshape=mesh(2,offset=.5)
    for dep in [0,1]:
        depths,mask,face=intersect(UV,[float(dep),0.,0.],R,C,sz,f)
        if front_only:mask&=face==2
        img=np.full(len(mask),34.)
        img[mask]=np.array([116.,162.,209.])[face[mask]]
        img+=gen.normal(0,1.65,len(mask))
        if empty:img[:]=45
        pair.append(cv2.GaussianBlur(img.reshape(Vshape).astype('u1'),(3,3),.65))
    if empty:q[:]=0
    return q.reshape(shape),pair,dict(front=int(np.sum((q>0)&(faces==2))),near=int(np.sum((q>0)&(faces!=2))),sz=sz,R=R)

