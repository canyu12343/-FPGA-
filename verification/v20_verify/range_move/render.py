"""Independent camera-forward controls. Does not import the measurement code."""
from dataclasses import dataclass
import numpy as np


@dataclass(frozen=True)
class Input:
    xy: np.ndarray
    focal: float
    baseline: float
    principal: np.ndarray
    sites: np.ndarray
    raw: np.ndarray


@dataclass(frozen=True)
class Label:
    dims: np.ndarray
    center: np.ndarray
    limit: float


def project(p, f, c):
    return f*(p[...,:2]/p[...,2:])+c


def visible(a, quad, margin):
    """All corners of the square aperture must be inside the projected wall."""
    sides = np.roll(quad,-1,axis=0)-quad
    perp = sides[:,[1,0]]*[-1,1]
    scale = abs(perp).sum(axis=1)
    d = np.sum((a[:,None]-quad)*perp,axis=-1)
    return ((d>scale*margin).all(1) | (d < -scale*margin).all(1))


def sample(quad, pixels, f, c, base):
    # Select addresses using noisy left image corners alone. The real wall
    # is used only to render depth and occlusions for those integer pixels.
    m = np.linspace(.14,.86,7)
    along = quad[1]-quad[0]
    up = quad[3]-quad[0]
    bottom = pixels[0]+m[:,None]*(pixels[1]-pixels[0])
    top = pixels[3]+m[:,None]*(pixels[2]-pixels[3])
    region = bottom+m[:,None,None]*(top-bottom)
    u = np.rint(region.reshape(-1,2)).astype(int)
    rays = np.c_[(u-c)/f, np.ones(len(u))]
    normal = np.cross(along,up)
    xyz = rays*((quad[0]@normal)/(rays@normal))[:,None]
    shift = [base,0.,0.]
    right = project(xyz-shift,f,c)
    mask = visible(u,project(quad,f,c),5.) & visible(right,project(quad-shift,f,c),5.)
    idx = np.unique(u,axis=0,return_index=True)[1]
    keep = np.zeros(len(u),bool)
    keep[idx] = True
    disparity = u[:,0]-right[:,0]
    assert np.all((disparity>1)&(disparity<94))
    return u, disparity, mask&keep


def make(index, hd, slide, bias=0., *, clean=False, independent=False, edge_error=.20,
         with_anchor=None):
    """Same box, angles, silhouette perturbations and per-frame noise across treatments."""
    g = np.random.default_rng(84701+index)
    j = index%3
    base = 30.4
    f, w, h = (1120.,1280,720) if hd else (600.,640,480)
    c = np.array([(w-1)/2.,(h-1)/2.])
    dims = g.uniform([330.,155.,225.],[420.,218.,280.])
    yaw = np.deg2rad(g.uniform([27.,44.,59.],[35.,53.,68.]))
    distance = (j+1)*1000.
    # Stationary means same centre for all stops. Slide means a change
    # in ground distance, no change in optics or number of Q6 exposures.
    y_camera = g.uniform(355.,420.)
    pitch,roll = np.radians(g.uniform([9.,-2.],[13.,2.]))
    ca,sa = np.cos(pitch),np.sin(pitch)
    cr,sr = np.cos(roll),np.sin(roll)
    rotation = np.array([[cr,-sr,0.],[sr,cr,0.],[0.,0.,1.]])@np.array(
            [[1.,0.,0.],[0.,ca,-sa],[0.,sa,ca]])
    z = np.full(3,distance)
    if slide:
        z[1] *= 1.5 if j==0 else 2./3.
    z *= 1.+g.uniform(-.02,.02)
    x = g.uniform(-.03,.03)*distance
    pos = np.stack([np.full(3,x), np.full(3,y_camera-.5*dims[2]),z],axis=-1)
    center = pos@rotation.T
    # Front visible hinge joins two finite vertical walls. Midpoint optical
    # origin is midway between cameras and is NOT a constraint on fitting.
    a = np.c_[-np.cos(yaw),np.zeros(3),np.sin(yaw)]*dims[0]
    b = np.c_[np.sin(yaw),np.zeros(3),np.cos(yaw)]*dims[1]
    bottom = pos-.5*(a+b)+[0.,dims[2]*.5,0.]
    feet = np.stack([bottom+a,bottom,bottom+b],axis=1)
    pts = (np.stack([feet,feet-[0.,dims[2],0.]],axis=1)@rotation.T)+[base/2.,0.,0.]
    xy = project(pts,f,c)
    right = project(pts-[base,0.,0.],f,c)
    if np.min([xy,right])<2 or np.any(np.maximum(xy,right)>[w-3,h-3]):
        raise ValueError('cropped')
    rng = np.random.default_rng(250123+index+int(hd)*9999)
    if not clean:
        # Coherent endpoint and image shifts, repeated throughout each burst.
        xy += rng.normal(0.,edge_error,xy.shape)+rng.normal(0.,edge_error/2.,(3,1,1,2))
    sites, table, supported = [], [], []
    def face(a,k):
        return np.array([a[0,1],a[0,k],a[1,k],a[1,1]])
    for v,footprint in zip(pts,xy,strict=True):
        pairs = [sample(face(v,k),face(footprint,k),f,c,base) for k in (0,2)]
        p, d, m = (np.array(vv) for vv in zip(*pairs,strict=True))
        sites.append(p)
        table.append(d)
        supported.append(m)
    sites,table,supported=map(np.array,(sites,table,supported))
    d = table[:,None]+bias
    mask = supported[:,None]
    if clean:
        raw = np.broadcast_to(np.where(mask,np.rint(64*d),0),(3,8,2,49)).copy()
    else:
        drift = rng.normal(0.,.08,(3,8,1,1))
        common = drift.copy()
        drift += int(independent)*rng.normal(0.,.15,(3,1,1,1))
        if with_anchor is not None:
            with_anchor(common.reshape(3,8),drift.reshape(3,8),bias)
        address = sites[:,:,:,0]//4+w//4*(sites[:,:,:,1]//4)
        # Correlated 4x4 cell errors. Same noise table size in every arm.
        order = np.array([np.unique(k.reshape(-1),return_inverse=True)[1].reshape(2,49)
                          for k in address])
        pos = np.arange(3)[:,None,None,None],np.arange(8)[None,:,None,None],order[:,None]
        noise = rng.normal(0.,.20,(3,8,98))[pos]
        tag = rng.integers(0,100,(3,8,98))[pos]
        bad = rng.integers(64,94*64,(3,8,98))[pos]
        raw = np.where(~mask|(tag<22),0,np.where(tag>=98,bad,np.rint(64*(d+noise+drift))))
    return (Input(xy,f,base,c,sites,raw.astype(np.uint16)),
            Label(dims,center,(1.5,2.,3.)[j]))
