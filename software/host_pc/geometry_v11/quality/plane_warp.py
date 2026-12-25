"""Disparity-plane orientation from two views of a supported solid.

Only a previously accepted Q6 cuboid is eligible. A face in a pinhole pair
has affine inverse depth. Fit the common vertical turn of the measured
faces and the residual vertical registration, without estimating a map.
A local brightness offset and contrast are eliminated for each patch/eye.
Coordinates below are rectified pixel centres or millimetres.
"""
from dataclasses import dataclass
import numpy as np
import cv2
from scipy.ndimage import map_coordinates
from .. import panels
from ..panels import need
from ..joint import lines
from ..optics import projective as pg
from . import slabs


@dataclass(frozen=True)
class Domain:
    pose: pg.Pose
    k: np.ndarray
    x: np.ndarray
    y: np.ndarray
    groups: np.ndarray
    rays: np.ndarray
    anchor: np.ndarray
    d0: float
    vote: np.ndarray
    eyes: tuple


def geometry(pose,axis,x,y,groups,vote,eyes):
    """The eye midway between the cameras sees the mean image x."""
    c=pose.cam
    visible=lines.facing(pose.points(),c)
    id0=int(visible[1].astype(int)@lines.BITS)
    joint=pose.points()[id0]-[c["baseline_mm"]*.5,0.,0.]
    need(joint[2]>0 and np.all(visible.any(0)[axis]),"invisible_plane")
    q=c["fx"]*c["baseline_mm"]/joint[2]
    rays=panels.rays(np.c_[x+.5*c["d_cx"],y],c)
    return Domain(pose,axis,x,y,groups,rays,joint/joint[2],q,vote,eyes)


def prepare(pose,eyes,observed):
    """Use only stereo interiors with stable native samples and enough margin."""
    c=pose.cam
    q,valid=observed
    height,width=valid.shape
    p=pose.points()
    faces=lines.facing(p,c)
    proj=lines.projection(p,c)
    mid=proj.mean(0)
    fB=c["fx"]*c["baseline_mm"]
    rows=[]
    for j,bit in enumerate(lines.BITS):
        if not faces[:,j].any():continue
        a=bit if faces[1,j] else 0
        b,d=lines.BITS[lines.BITS!=bit]
        poly=mid[a+np.array([0,b,b+d,d])]
        x0,y0=np.maximum([4,4],np.floor(poly.min(0)).astype(int)-1)
        x1,y1=np.minimum([width-5,height-5],np.ceil(poly.max(0)).astype(int)+2)
        if min(x1-x0,y1-y0)<11:continue
        mask=np.zeros((y1-y0,x1-x0),"u1")
        cv2.fillConvexPoly(mask,np.rint((poly-[x0,y0])*32).astype("i"),1,shift=5)
        margin=cv2.distanceTransform(mask,cv2.DIST_L2,5)
        if margin.max()<5.:continue
        y,x=np.nonzero(margin>=np.clip(.42*margin.max(),4.5,8.))
        if len(x)<35:continue
        x,y=x+x0,y+y0
        n=pose.axes[j]
        den=n@(p[a]-[c["baseline_mm"]*.5,0.,0.])
        if abs(den)<2.:continue
        rays=panels.rays(np.c_[x+.5*c["d_cx"],y],c)
        code=c["d_cx"]+fB*(rays@n)/den
        u=np.rint(x+code*.5).astype(int).clip(0,width-1)
        v=np.rint(x-code*.5)
        measured=q[y,u].astype(float)/64.
        ok=(valid[y,u]&(np.minimum(u,v)>=4)&(np.maximum(u,v)<width-5)&
            (abs(code-measured)<.85)&(code>1.))
        if ok.sum()<max(32,.20*len(x)):continue
        x,y=x[ok],y[ok]
        # Stratify over the whole face. Uniform raster decimation can alias
        # a printed grid. Deterministic positions depend only on pixel indices.
        if len(x)>5600:
            pick=((x*71+y*133+x*y*23)%997)<(5600*997/len(x))
            x,y=x[pick],y[pick]
        slot=(j*((height+13)//14)+y//14)*((width+13)//14)+x//14
        rows.append(np.c_[np.full(len(x),j),x,y,slot])
    need(rows,"no_photometric_surface")
    index,x,y,patch=np.vstack(rows).T.astype(int)
    counts=np.bincount(patch)
    keep=counts[patch]>=22
    need(keep.sum()>64,"small_interior")
    blocks,groups,count=np.unique(patch[keep],return_inverse=True,return_counts=True)
    need(len(blocks)>=3,"insufficient_texture_blocks")
    weight=np.minimum(1.,36./count)[groups]
    return geometry(pose,index[keep],x[keep],y[keep],groups,weight,eyes)


def warp(dom,theta,depth,free=False):
    """Return L-R pixel separation and yaw/depth Jacobian about the visible corner."""
    axes=dom.pose.axes
    n=axes@cv2.Rodrigues(theta*axes[0])[0].T
    d=np.cross(axes[0],n)
    j=dom.k
    norm=(n@dom.anchor)[j]
    need(np.all(abs(norm)>.025),"tangent_view")
    rel=np.einsum("ij,ij->i",n[j],dom.rays)/norm
    grad=(np.einsum("ij,ij->i",d[j],dom.rays)-rel*(d@dom.anchor)[j])/norm
    group=j if free else np.zeros_like(j)
    delta=(dom.d0+depth[group])
    out=rel*delta+dom.pose.cam["d_cx"]
    jac=np.zeros((len(out),len(depth)+1))
    jac[:,0]=grad*delta
    jac[np.arange(len(j)),1+group]=rel
    return out,jac


def read(image,x,y):
    """Smooth cubic cardinal basis with continuous coordinates and derivatives.

    The identical low-pass on both eyes suppresses sensor aliasing and
    preserves fractional shifts smaller than an OpenCV remap address step.
    """
    need(np.min(x)>2. and np.max(x)<image.shape[1]-3 and
         np.min(y)>2. and np.max(y)<image.shape[0]-3,"warp_leaves_frame")
    def at(b,a):
        return map_coordinates(image,(b,a),order=3,output=np.float64,prefilter=False)
    v=at(y,x)
    h=.04
    return v,(at(y,x+h)-at(y,x-h))/(2*h),(at(y+h,x)-at(y-h,x))/(2*h)


def normalized(group,values,jac):
    """Differentiate the contrast and mean, including their dependence on position."""
    counts=np.bincount(group)
    def mean(w):
        return np.bincount(group,weights=w)/counts
    v=values-mean(values)[group]
    sig=np.sqrt(mean(v*v)+1.e-6)
    z=v/sig[group]
    for col in jac.T:
        col-=mean(col)[group]
        col-=z*mean(col*z)[group]
        col/=sig[group]
    return z,jac,sig


def observe(dom,state):
    """The nuisance vertical shift is positive if the feature is lower on the right."""
    d,j=warp(dom,state[0],state[2:],len(state)==5)
    sides=[]
    for image,s in zip(dom.eyes,(.5,-.5),strict=True):
        v,gx,gy=read(image,dom.x+s*d,dom.y-s*state[1])
        jac=s*gx[:,None]*j
        jac=np.column_stack((jac[:,0],-s*gy,jac[:,1:]))
        sides.append(normalized(dom.groups,v,jac))
    (p,h,a),(q,g,b)=sides
    groups=dom.groups
    n=np.bincount(groups)
    rho=np.bincount(groups,weights=p*q)/n
    visible=(np.minimum(a,b)>2.)&(rho>.58)
    need(visible.sum()>=3,"insufficient_stereo_texture")
    # One 14 x 14 block has a limited number of independent gradients.
    # A confidence floor avoids treating two near-identical captures as exact.
    spread=np.clip(2.*(1.-rho),.07**2,.6**2)
    score=dom.vote*(visible/np.maximum(spread,.01)/6.)[groups]
    return p-q,h-g,score,visible,rho


def turn(dom,free=False,steps=8):
    """Joint fit on the supported interiors. Neither labels nor range bins enter it."""
    n=3 if free else 1
    x=np.zeros(2+n)
    scale=np.r_[np.deg2rad(4.),.50,np.full(n,.19)]
    prior=np.diag(1./scale**2)
    for iteration in range(steps+1):
        residual,j,w,visible,corr=observe(dom,x)
        weight=w/np.hypot(1.,residual/.28)
        precision=(j.T*weight)@j+prior
        update=np.linalg.solve(precision,-(j.T*weight)@residual-prior@x)
        need(np.isfinite(update).all(),"nonfinite_orientation")
        if max(abs(update/scale))<1.e-3 or iteration==steps:break
        x+=update/max(1.,np.max(abs(update/scale)))
        need(abs(x[0])<np.deg2rad(12.) and abs(x[1])<=1.25 and
             max(abs(x[2:]))<.85,"warp_outside_capture")
    observed=np.bincount(dom.k[visible[dom.groups]],minlength=3)
    sigma=np.sqrt(np.diag(np.linalg.inv(precision)))
    report=dict(yaw_deg=float(np.degrees(x[0])),vertical=float(x[1]),peak_shift=x[2:].tolist(),
                block_count=int(visible.sum()),pixel_counts=observed.tolist(),free_offset=free,
                median_ncc=float(np.median(corr[visible])),local_std_deg=float(np.degrees(sigma[0])),
                step_deg=float(np.degrees(update[0])))
    return x,report


def realize(system,domain,*,free=False,anchor=False,estimate=None):
    """Reconstruct the six boundaries using the new axes but the original Q6 data."""
    x,diag=turn(domain,free=free) if estimate is None else estimate
    seed=domain.pose
    shift=seed.axes[0]*x[0]
    axes=seed.axes@cv2.Rodrigues(shift)[0].T
    side=seed.side.copy()
    center=seed.center.copy()
    if anchor:
        # A pure turn about the near corner. Preserve the outer vertical
        # bearings in the central camera when both upright faces are visible.
        vis=lines.facing(seed.points(),seed.cam)
        origin=vis[1].astype(int)@lines.BITS
        joint=seed.points()[origin]
        base=np.array([seed.cam["baseline_mm"]*.5,0.,0.])
        corner=joint-base
        for j in (1,2):
            if not vis[:,3-j].any():continue
            edge=seed.points()[origin^lines.BITS[j]]-base
            direction=axes[j]*(-1. if origin&lines.BITS[j] else 1.)
            # Intersect the two rays in the horizontal plane.
            up=axes[0]
            normal=np.cross(up,edge)
            denominator=normal@direction
            need(abs(denominator)>5.,"unresolved_yaw")
            side[j]=-(normal@corner)/denominator
        need(min(side)>0,"behind_pole")
        center=joint-(pg.BITS[origin]*side)@axes
    trial=slabs.System(system.chart,pg.Pose(center,axes,side,seed.cam),system.data,
                       system.groups,system.delta,system.report,system.method)
    trial.before=lines.projection(seed.points(),seed.cam)
    out=trial.solve()
    result=pg.Pose.read(out["corners"],seed.cam)
    need((lines.facing(result.points(),seed.cam)==lines.facing(seed.points(),seed.cam)).all(),
         "visibility_changed")
    need(out["shift"]<=4. and max(abs(np.log(result.side/seed.side)))<np.log(1.15),
         "large_boundary_change")
    error=float(np.median(abs(system.data.error(seed.points(),seed.cam))))
    need(out["native_px"]<=min(.28,error+.045),"native_conflict")
    return dict(out,diagnostic=dict(applied=True,**diag))
