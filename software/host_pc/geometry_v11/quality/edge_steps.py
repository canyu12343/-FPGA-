"""Optical edges of two visible upright walls in a calibrated stereo pair.

Measure local centres of blurred steps. A strong stripe inside a wall does not
vote for the entire line when it cannot be traced all the way to the ends.
When the near and far lid ridges merge, follow their outer envelope once.
"""
import cv2
import numpy as np
from ..panels import need
from ..joint import lines
from . import horizon_fit as hf


def strokes(eyes,vertices,cam,radius=3.):
    """Signed evidence from local probe pairs, with bounded weight per segment."""
    pairs=np.array(lines.visible(vertices,cam),int)
    ids=pairs[:,:2]
    points=lines.projection(vertices,cam)
    tangent=points[:,ids[:,1]]-points[:,ids[:,0]]
    length=np.linalg.norm(tangent,axis=2)
    normal=tangent[:,:,[1,0]]*[-1.,1.]/np.maximum(.01,length[...,None])
    u=np.linspace(.065,.935,44)
    span=vertices[ids[:,1]]-vertices[ids[:,0]]
    middle=vertices[ids[:,0],None]+span[:,None]*u[:,None]
    projected=lines.projection(middle,cam)
    # A single ridge on the other side of a shallow lid is ambiguous.
    # Do not count the same image transition for two segments.
    eligible=np.broadcast_to((length.min(0)>7.)[:,None],(len(ids),len(u))).copy()
    close=np.zeros_like(eligible)
    for i,(a,b) in enumerate(ids):
        if a^b==1:continue
        for j,(c,d) in enumerate(ids):
            if i==j or a^b!=c^d:continue
            w=projected[0,i]-points[0,c]
            fraction=(w@tangent[0,j])/max(1.,length[0,j]**2)
            close[i]|=(abs(w@normal[0,j])<3.2)&(fraction>0.)&(fraction<1.)
        if not pairs[i,2]:eligible[i]&=~close[i]
    step=.25
    offsets=step*np.arange(-int(radius/step)-9,int(radius/step)+10)
    nodes=projected[:,:,:,None]+normal[:,:,None,None]*offsets[:,None]
    height,width=eyes[0].shape
    eligible&=np.all((nodes>1.)&(nodes<[width-2,height-2]),axis=(0,3,4))
    values=np.array([lines.sample(img,s) for img,s in zip(eyes,nodes,strict=True)])
    raw=values[...,12:-6]-values[...,6:-12]
    spread=values[...,18:]-values[...,:-18]
    # Maximum filter is local in the direction perpendicular to each ray.
    energy=raw/(8.+.36*abs(spread))
    a,b=energy
    both=np.minimum(abs(a),abs(b))*(a*b>0.)*np.sign(a)
    across=offsets[9:-9]
    weight=np.exp(-.5*(across/(radius*.8))**2)
    signs=np.sign(both*np.maximum(0.,abs(both)-.05))
    alpha=np.maximum(np.abs(both),0.)*(np.minimum(abs(raw[0]),abs(raw[1]))>2.3)
    total=np.sum(eligible[...,None]*both*weight,axis=(1,2))
    orient=np.sign(total)[:,None,None]
    high=(signs==orient)
    # Repetitive printing may change the polarity on part of the same edge.
    utility=alpha*(.25+.75*high)*weight
    best=utility.argmax(2)
    quality=np.take_along_axis(utility,best[...,None],2)[...,0]
    local=(abs(across-across[best][...,None])<=1.45)
    # Separate subpixel centres for both eyes. Compute a quadratic local fit
    # to the band-limited derivative, not to the uncalibrated intensity level.
    d=raw*orient
    local_max=(d*local).argmax(3)
    k=local_max.clip(2,len(across)-3)
    def take(offset):return np.take_along_axis(d,(k+offset)[...,None],3)[...,0]
    low,v,high=take(-2),take(0),take(2)
    curvature=v*2.-low-high
    delta=np.clip(.5*(high-low)/np.maximum(curvature,.001),-1.,1.)
    location=across[k]+.50*delta
    good=(quality>.10)&eligible&(abs(location[0]-location[1])<1.1)
    good&=((k==local_max)&(v>2.6)&(curvature>0.)&(abs(location)<radius-.18)).all(0)
    # A spot near the centre of the face does not by itself define a long edge.
    useful=good.mean(1)>.32
    useful&=good[:,:16].sum(1)>=3
    useful&=good[:,-16:].sum(1)>=3
    keep=good&useful[:,None]
    need(np.count_nonzero(useful)>=4,"few_continuous_lines")
    i,j=np.nonzero(keep)
    target=projected[:,i,j]+normal[:,i]*location[:,i,j,None]
    sites=np.minimum(16.,np.maximum(1.,length.min(0)/6.))
    sigma=.36+.18*close[i,j]+.02*(1-pairs[i,2])
    noise=sigma*np.sqrt(len(u)/(sites[i]*np.minimum(1.,quality[i,j]*1.5)))
    return lines.Lines(ids[i],target,noise,quality.mean(1),pairs[:,2].astype(bool),good.mean(1))


def refine(c,ev,scan,k,steps=3,*,sampler=strokes,ratio=.25):
    """Estimate the contacts from image rays while retaining native scale evidence."""
    from ..joint import bundle
    from .. import measure
    cam=c.cam
    x0=np.r_[scan.edges,scan.foot[k],scan.roof[k],scan.theta[k],scan.disparity[k],0.]
    state=x0.copy()
    base=hf.vertices(c,x0)
    span=np.ptp(scan.edges)
    scales=np.r_[1.,1.,1.,1.,1.,1./span,.10,.25]
    for it in range(steps):
        v=hf.vertices(c,state)
        line=sampler(ev.eyes,v,cam,max(2.5,4.-it*.7))
        plane=bundle.quantized_observations(cam,v,*ev.observed)
        def residual(vec):
            xyz=hf.vertices(c,vec)
            proj=lines.projection(xyz,cam)
            proj[1,:,1]+=vec[7]
            a=line.distance(proj)/line.spread
            b=plane.error(xyz,cam)*plane.inverse_sigma
            g=(vec[3]-c.h*vec[6]/c.B)/max(2.,.024*vec[3])
            return np.r_[a.ravel(),b*ratio,g,(vec[:5]-x0[:5])/4.,(vec[6]-x0[6])/.45,vec[7]/.35]
        for _ in range(4):
            error=residual(state)
            jac=np.stack([(residual(state+delta)-error)/.001 for delta in .001*np.diag(scales)],1)
            w=1./np.hypot(1.,error/.68)
            a=jac.T*w
            step=np.linalg.solve(a@jac+np.eye(8)*.0001,-a@error)
            state+=step*scales
            need(min(np.diff(state[:3]))>5. and abs(state[6]/x0[6]-1.)<.09 and
                 abs(state[5]-x0[5])<.19 and max(abs(state[:5]-x0[:5]))<6. and
                 abs(state[7])<1.2,"unbounded_angular_solution")
            if np.linalg.norm(step)<.003:break
    v=hf.vertices(c,state)
    dims=lines.basis(v)[1]
    box=measure.geometry(dims[[1,2,0]],v,cam)
    box["method"]="facets"
    return box,state
