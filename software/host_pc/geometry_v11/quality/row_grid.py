"""Design a *trial* right-camera inverse grid from signed row residuals.

No board connection. A local prediction decays to zero outside the observed
area. Compose on raw sensor coordinates once, before the existing Q12.4
quantizer. Never re-interpolate a received depth or rectified picture.
"""
import numpy as np
from ..panels import need


def fit(bursts,design):
    # Format of the tile statistic: cell, frames, u, v, dy, spatial and
    # temporal spread. One vote per burst per populated cell.
    a=np.vstack(bursts)
    need(a.ndim==2 and a.shape[1]==7 and np.isfinite(a).all() and len(a)>=36,"sparse_input")
    need((a[:,1]>=4).all() and (a[:,1]<=8).all() and
         ((a[:,2:4]>=0)&(a[:,2:4]<[640,480])).all(),"bad_cell")
    p=a[:,2:4]
    delta=a[:,4]
    s,t=a[:,5:].T
    weight=1./(1.+(s/.12)**2+(t/.08)**2)
    y,x=np.mgrid[0:481:16,0:641:16]
    z=np.stack((x,y),axis=-1).reshape(-1,2)
    local=np.exp(-np.sum(((z[:,None,:]-p)/48.)**2,axis=2)*.5)*weight
    evidence=local.sum(1)
    if design=="local":
        # Smooth, robust grey-level alignment. Add one vote for no correction.
        estimate=np.zeros(len(z))
        for _ in range(5):
            w=local/np.hypot(1.,(estimate[:,None]-delta)/.11)
            estimate=w@delta/(1.+w.sum(1))
    elif design=="lens":
        # A shared focal scale, rotation, radial mismatch and decentering.
        # Dampen unsupported corners instead of extrapolating a polynomial.
        def jacobian(uv):
            u,v=(uv-[320.,240.]).T/320.
            rr=u*u+v*v
            return np.column_stack((np.ones_like(u),u,v,v*rr,v*rr**2,rr+2*v*v,2*u*v))
        j=jacobian(p)
        w=weight.copy()
        for _ in range(6):
            beta=np.linalg.solve((j.T*w)@j+.03*np.eye(j.shape[1]),(j.T*w)@delta)
            w=weight/np.hypot(1.,(j@beta-delta)/.09)
        estimate=(jacobian(z)@beta)*evidence/(1.+evidence)
    else:raise ValueError("unknown_family")
    estimate[evidence<.9]=0.
    # Taper gently where the last row of the input map cannot be sampled.
    grid=np.clip(estimate.reshape(y.shape),-.60,.60)
    grid[0,:]=grid[-1,:]=0.
    need(np.isfinite(grid).all(),"invalid_shift")
    return grid


def corrected(data,shift):
    base=np.frombuffer(data,"<i2").reshape(31,41,4)
    need(shift.shape==base.shape[:2] and np.isfinite(shift).all() and
          np.max(abs(shift))<=.61 and not np.any(shift[[0,-1]]),"unsupported_grid")
    b=base[:,:,2:].astype(np.int32)
    dy=np.diff(b,axis=0)
    slope=np.where(shift[1:-1,:,None]>0.,dy[1:],dy[:-1])
    need(np.max(abs(slope))<512,"disconnected_grid")
    # Control grid spacing is 16 output pixels. Displacements on the raw
    # side are measured in sixteenths of one pixel.
    change=np.rint(slope*shift[1:-1,:,None]/16.).astype(int)
    dest=base.copy()
    target=b[1:-1]+change
    need((abs(target)<=32767).all() and np.max(abs(change))<16,"overflow")
    dest[1:-1,:,2:]=target
    need(np.array_equal(base[:,:,:2],dest[:,:,:2]),"left_changed")
    return dest.tobytes()
