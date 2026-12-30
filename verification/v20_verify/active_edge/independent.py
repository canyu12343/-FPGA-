"""Independent vertex-only solver. Receives no object or target dimensions.

Assumes correct corner correspondences in both eyes. Reconstruct approximate
XYZ by disparity and rectify the recovered three axes by a polar decomposition.
Then fit six independent pose parameters and three side lengths, directly in
the two image planes. Neither the planner's projection Jacobian nor a ground
plane enters the fit.
"""
import numpy as np

def feature(ids):
    return ((np.asarray(ids)[:,None] & (1,2,4))!=0).astype(float)-.5


def project(points,cam):
    uv=np.empty((len(points),2,points.shape[1],2))
    for eye in (0,1):
        uv[:,eye,:,0]=(cam['cx']-eye*cam['d_cx']+
            cam['fx']*(points[:,:,0]-eye*cam['baseline_mm'])/points[:,:,2])
        uv[:,eye,:,1]=cam['cy']+cam['fy']*points[:,:,1]/points[:,:,2]
    return uv


def polar(axes):
    u,_,vt=np.linalg.svd(axes)
    return u@vt


def fit(images,ids,cam):
    n=len(images)
    code=feature(ids)
    assert n and len(ids)>=6 and images.shape==(n,2,len(ids),2)
    left,right=images[:,0],images[:,1]
    delta=left[:,:,0]-right[:,:,0]-cam['d_cx']
    valid=delta.min(1)>1.
    z=cam['fx']*cam['baseline_mm']/np.maximum(delta,1.)
    points=np.stack(((left[:,:,0]-cam['cx'])*z/cam['fx'],
                     ((left[:,:,1]+right[:,:,1])*.5-cam['cy'])*z/cam['fy'],z),axis=2)
    basis=np.column_stack((np.ones(len(ids)),code))
    assert np.linalg.matrix_rank(basis)==4
    estimate=np.linalg.pinv(basis)@points
    center=estimate[:,0]
    size=np.linalg.norm(estimate[:,1:],axis=2)
    axes=polar(estimate[:,1:]/np.maximum(size[:,:,None],1.e-6))
    eyes=np.array([[0,0,0],[cam['baseline_mm'],0,0]])
    for _ in range(6):
        offsets=(code*size[:,None,:])@axes
        xyz=center[:,None]+offsets
        xyz_eye=xyz[:,None]-eyes[:,None]
        valid&=xyz[:,:,2].min(1)>60.
        # Bound arithmetic for trials already marked invalid.
        xyz[:,:,2]=np.maximum(60.,xyz[:,:,2])
        x,y,w=xyz_eye.transpose(3,0,1,2)
        a=cam['fx']/xyz[:,None,:,2]
        b=cam['fy']/xyz[:,None,:,2]
        J=np.zeros((*x.shape,2,3))
        J[...,0,0]=a
        J[...,1,1]=b
        J[...,0,2]=-a*x/xyz[:,None,:,2]
        J[...,1,2]=-b*y/xyz[:,None,:,2]
        G=np.empty((*offsets.shape,9))
        G[...,:3]=np.eye(3)
        G[...,3:6]=np.cross(np.eye(3),offsets[:,:,None,:]).swapaxes(-1,-2)
        G[...,6:]=axes[:,None].swapaxes(-1,-2)*code[:,None,:]
        A=(J@G[:,None]).reshape(n,-1,9)
        errors=(images-project(xyz,cam)).reshape(n,-1,1)
        u,s,vt=np.linalg.svd(A,full_matrices=False)
        valid&=s[:,-1]>1.e-8
        d=(vt.transpose(0,2,1)@((u.transpose(0,2,1)@errors)/np.maximum(s[:,:,None],1.e-8)))[:,:,0]
        center+=np.clip(d[:,:3],-250.,250.)
        direction=np.clip(d[:,3:6],-.4,.4)
        axes=polar(axes+np.cross(direction[:,None,:],axes))
        size+=np.clip(d[:,6:],-150.,150.)
        if np.abs(d).max()<1.e-7:
            break
    valid&=np.isfinite(size).all(1)&(size.min(1)>1.)&(np.max(abs(d),axis=1)<.02)
    out=np.column_stack((size[:,1:].max(1),size[:,1:].min(1),size[:,0]))
    out[~valid]=np.nan
    return out
