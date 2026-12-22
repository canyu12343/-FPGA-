"""Fit a blurred optical step, with two brightness levels free per sample.

Both eyes choose their own transition width. The common cuboid constrains
their centres. All shapes have the same nine parameters irrespective of
object identity or range. Uses only left/right rectified intensities for the
line measurements. All scale observations come from FPGA disparities.
"""
from functools import lru_cache
import numpy as np
from scipy.special import erf
from ..panels import need
from .. import measure
from ..joint import lines
from ..optics import edgels


@lru_cache(1)
def templates():
    # Symmetry about zero avoids any preference for light against dark or
    # for one of the two silhouette directions. Profile coordinates in px.
    grid=np.arange(-4.,4.01,.5)
    locations=np.arange(-16,17)*.10
    sigma=np.array([.70,1.10,1.65,2.25])
    basis=erf((grid[None,None,:]-locations[:,None])/(np.sqrt(2.)*sigma[:,None,None]))
    basis-=basis.mean(axis=2,keepdims=True)
    norm=np.linalg.norm(basis,axis=2)
    return grid,locations,sigma,(basis/norm[...,None]).reshape(-1,len(grid)),norm


def locate(values):
    """Remove the optimal constant offset and gain analytically."""
    grid,locations,sigmas,basis,norm=templates()
    shape=values.shape[:-1]
    signal=values.reshape(-1,len(grid)).astype(float)
    signal-=signal.mean(1,keepdims=True)
    energy=np.maximum(1.,np.sum(signal*signal,1))
    # A full response curve is needed. The peak alone misses flat likelihoods.
    dot=signal@basis.T
    sse=np.maximum(0.,energy[:,None]-dot*dot)
    merit=sse.reshape(len(signal),len(sigmas),-1).min(1)
    ii=np.arange(len(signal))
    ix=merit.argmin(1)
    width=(sse.argmin(1)//len(locations))
    beta=dot[ii,width*len(locations)+ix]/norm[width,ix]
    residual=merit[ii,ix]
    # Quadratic refinement inside the finite search support.
    j=ix.clip(1,len(locations)-2)
    u,v,w=[merit[ii,j+i] for i in (-1,0,1)]
    shift=(.5*(u-w)/np.maximum(1.e-6,u+w-2*v)).clip(-.5,.5)
    mu=locations[ix]+shift*.10
    coherence=1.-residual/energy
    snr=abs(beta)/np.sqrt(1.+residual/(len(grid)-3))
    reliable=(ix==j)&(coherence>.60)&(snr>1.4)&(abs(beta)>3.)
    return tuple(x.reshape(shape) for x in (mu,sigmas[width],beta,reliable,coherence))


def optical(eyes,vertices,cam,radius=5.):
    uv,partners,gap,outer,mixed=edgels.outline(vertices,cam)
    center,normal,t,valid,deriv,x,length=edgels.profiles(eyes,uv,radius)
    shift,good,strength=edgels.trace(deriv,valid,x,t,radius)
    # Only the neighbourhood of a jointly acquired candidate is fitted.
    xy=center+normal[:,:,None]*shift[:,:,:,None]
    displacement=templates()[0]
    nodes=xy[:,:,:,None]+normal[:,:,None,None]*displacement[:,None]
    profiles=np.array([lines.sample(im,w) for im,w in zip(eyes,nodes,strict=True)])
    mu,width,contrast,ok,confidence=locate(profiles)
    selected=good&ok.all(0)&(contrast[0]*contrast[1]>0.) & (abs(mu[0]-mu[1])<1.)
    offsets=shift+mu
    # Only a single step is observable on a merged pair. Do not allow a
    # free blur parameter to separate two ridges that the optics merge.
    selected&=(abs(offsets[0]-offsets[1])<=1.15)
    trust=strength*confidence.min(0)*selected
    adequate=(selected.mean(1)>.27)&(trust.mean(1)>.14)
    need(adequate.sum()>=4,"insufficient_blurred_edges")
    a,b=np.nonzero(selected&adequate[:,None])
    target=center[:,a,b]+offsets[:,a,b,None]*normal[:,a]
    effective=np.minimum(16.,length/8.)
    uncertainty=np.hypot(np.where(outer,.42,.72),mixed*(gap*.42+.2))
    sigma=np.hypot(uncertainty[a],abs(width[0,a,b]-width[1,a,b])*.28)
    spread=sigma*np.sqrt(len(t)/(effective[a]*trust[a,b]))
    edges=np.c_[2*a,2*a+1]
    return edgels.Edges(edges,partners,target,spread,trust.mean(1),int((mixed*adequate).sum()))


def repeat(engine,frames,cam):
    """Re-estimate this same burst, retaining an actually observed rigid pose."""
    live=[]
    for j,f in enumerate(frames):
        left,right,q,c=measure.planes(f)
        try:live.append((j,engine.update((left,right),q,c)))
        except measure.NUMERIC:continue
    need(len(live)>=5 and sum(k<4 for k,_ in live)>=2 and sum(k>=4 for k,_ in live)>=2,"few_time_votes")
    points=np.asarray([m["corners"] for _,m in live])
    tips=np.log(np.asarray([m["dims"] for _,m in live]))
    need(np.ptp(tips,axis=0).max()<.04,"time_variation")
    # Medoid avoids mixing positions or blending a stale dimension into a new pose.
    dist=np.linalg.norm(points[:,None]-points,axis=-1)
    j=dist.mean((1,2)).argmin()
    pick,box=live[j]
    return dict(box,member=pick,votes=len(live),same_burst=True)
