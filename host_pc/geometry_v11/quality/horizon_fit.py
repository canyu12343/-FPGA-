"""Joint search for two contacts on a horizontal support.

This is an experimental proposal generator. The vanishing direction of each
bottom edge is the normal direction of the opposite wall. After aligning
the camera with the support normal, inverse depth along the two walls is
piecewise affine in column. At a given yaw, both foot segments therefore
have only one unknown ordinate. The top contour has a different ordinate
and changes its visible branches at the horizon.
"""
from dataclasses import dataclass
import numpy as np
import cv2
from .. import field_corner as fc,measure
from ..joint import uprights
from ..panels import need


def factors(xs,theta,f,columns):
    """Relative front and rear inverse depth in the gravity-aligned chart."""
    left,middle,right=xs
    a=np.tan(theta)
    lo=1./(middle+f*a)
    hi=-a/(f-middle*a)
    xl,xr=left-middle,right-middle
    dl=1.+lo*xl
    dr=1.+hi*xr
    u=columns[None,:]-middle
    front=1.+np.minimum(u*lo[:,None],u*hi[:,None])
    back=np.maximum(dl[:,None]*(1.+(hi/(1.+hi*xl))[:,None]*(u-xl)),
                    dr[:,None]*(1.+(lo/(1.+lo*xr))[:,None]*(u-xr)))
    return front,back,dl,dr


def along(x0,x1,n):
    margin=min(.19,2.8/(x1-x0))
    return np.linspace(x0+(x1-x0)*margin,x1-(x1-x0)*margin,n)


def slopes(chart,cols,mode,edges):
    """Simultaneously profile distance and yaw using voted upright columns."""
    l,m,r=edges
    ids=(cols.x>l+1)&(cols.x<r-1)&(abs(cols.disparity/mode.disparity-1.)<.32)
    ids&=abs(cols.height/mode.height-1.)<.43
    x=cols.x[ids]
    d=cols.disparity[ids]
    need(len(d)>=4,"sparse_wall_range")
    theta=np.deg2rad(np.arange(9.,82.,1.))-np.arctan(m/chart.F)
    z,_,dl,dr=factors(edges,theta,chart.F,x)
    sel=(np.minimum(dl,dr)>.48)&(np.maximum(dl,dr)<1.)
    need(sel.any(),"grazing_corner")
    z,theta=z[sel],theta[sel]
    estimate=d/z
    weight=np.minimum(1.,np.sqrt(cols.votes[ids]/40.))
    peak=np.median(estimate,axis=1)
    for _ in range(3):
        residual=z*peak[:,None]-d
        prob=weight/(1.+(residual/.22)**2)
        peak=(prob*estimate).sum(1)/np.maximum(1.e-6,prob.sum(1))
    quality=(weight/(1.+((z*peak[:,None]-d)/.28)**2)).sum(1)/weight.sum()
    return theta,peak,quality


def profile(chart,eyes,x,d,domain):
    """Take the harmonic mean of localized signed steps read from both eyes."""
    lo,hi=int(np.floor(domain.min()))-7,int(np.ceil(domain.max()))+7
    need(0<hi-lo<1100,"off_image")
    stride=.5
    y=np.arange(lo,hi+stride,stride)
    signals=[]
    for eye,image in enumerate(eyes):
        levels,good=chart.sample(image,x[None,:],y[:,None],d[None,:],eye)
        diff=levels[10:]-levels[:-10]
        grad=levels[7:-3]-levels[3:-7]
        delta=np.where(good[10:]&good[:-10],grad,0.)
        # Saturate high-contrast printing without flattening the gradient maximum.
        signals.append(delta/(14.+.54*abs(diff)))
    l,r=signals
    value=np.where(l*r>0.,2.*l*abs(r)/(.015+abs(l)+abs(r)),0.)
    value=np.clip(value,-1.2,1.2)
    return (lo+5*stride,stride,np.ascontiguousarray(value,dtype="f"))


def accumulate(curves,signals):
    start,step,gray=signals
    y=np.ascontiguousarray((curves-start)/step,dtype="f").reshape(-1,curves.shape[-1])
    x=np.broadcast_to(np.arange(y.shape[1],dtype="f"),y.shape)
    q=cv2.remap(gray,x,y,cv2.INTER_LINEAR).reshape(curves.shape)
    left,right=np.split(q,2,axis=-1)
    def part(v):
        return .55*abs(v.mean(-1))+.45*np.abs(v).mean(-1)
    a,b=part(left),part(right)
    return np.sqrt((a+.01)*(b+.01))-.01


def curve_search(chart,eyes,x,expected,span,gain,distance,*,far=None):
    """Maximize a two-eye contour score over the common central intercept."""
    grid=np.linspace(-span,span,1+int(np.ceil(span/.58))*2)
    y0=expected[:,None]+grid
    depths=gain[:,None,:]
    if far is not None:
        depths=np.where(y0[:,:,None]>0.,far[:,None,:],depths)
    curves=depths*y0[:,:,None]
    focus=np.median(gain*distance[:,None],axis=0)
    data=profile(chart,eyes,x,focus,curves)
    signal=accumulate(curves,data)
    weight=signal*np.exp(-.5*(grid/(span*.75))**2)
    best=weight.argmax(1)
    row=np.arange(len(best))
    return weight[row,best],y0[row,best]


@dataclass
class Sweep:
    edges:np.ndarray
    theta:np.ndarray
    disparity:np.ndarray
    foot:np.ndarray
    roof:np.ndarray
    q:np.ndarray
    foot_signal:np.ndarray
    roof_signal:np.ndarray
    score:np.ndarray

    def pose(self,chart,k):
        x=fc.Profile(*self.edges,self.disparity[k],self.theta[k])
        scale=chart.B/x.peak
        local=fc.Chart((chart.n,self.foot[k]*scale),chart.cam)
        box=local.box(x,(self.foot[k]-self.roof[k])*scale)
        box["method"]="facets"
        return box


def sweep(chart,ev,columns,mode,edges):
    l,m,r=edges=np.asarray(edges,float)
    need(min(m-l,r-m)>6.,"narrow_projection")
    theta,p,q=slopes(chart,columns,mode,edges)
    x=np.r_[along(l,m,33),along(m,r,33)]
    front,back,_,_=factors(edges,theta,chart.F,x)
    b=chart.h*p/chart.B
    t=b-mode.height*p/chart.B
    foot_strength,foot=curve_search(chart,ev.eyes,x,b,max(7.,.042*np.median(b)),front,p)
    height=max(12.,mode.height*mode.disparity/chart.B)
    roof_strength,roof=curve_search(chart,ev.eyes,x,t,min(52.,max(12.,height*.25)),front,p,far=back)
    score=(foot_strength+.035)*(roof_strength+.07)**.6*(q+.05)
    return Sweep(edges,theta,p,foot,roof,q,foot_strength,roof_strength,score)


def vertices(c,state):
    """Lift the three vertical bearings and two horizontal intercepts to metric 3D."""
    l,m,r,b,t,phi,p=state[:7]
    a=np.tan(phi)
    left=1.+(l-m)/(m+c.F*a)
    right=1.-a*(r-m)/(c.F-m*a)
    need(l<m<r and 0.<left<1. and 0.<right<1. and b>t and p>0.,"invalid_contacts")
    # Centre, left, right, rear in that order. Odd vertex IDs are the roof.
    size=c.B/p
    center=m*c.u+c.F*c.t
    v1=(l*c.u+c.F*c.t)/left
    v2=(r*c.u+c.F*c.t)/right
    base=np.stack([center,v1,v2,v1+v2-center])
    return ((base[:,None,:]-np.array([b,t])[:,None]*c.n).reshape(8,3))*size


def observe(chart,ev,v,radius):
    """Use jointly visible optical samples with no duplicated depth interpolation."""
    from ..joint import lines,bundle
    from . import silhouette
    strokes=[]
    for sampler in (silhouette.paired,lines.extract):
        try:strokes.append(sampler(ev.eyes,v,chart.cam,radius))
        except measure.NUMERIC:continue
    need(strokes,"missing_straight_edges")
    data=bundle.quantized_observations(chart.cam,v,*ev.observed)
    return strokes,data


def polish(chart,ev,scan,k,loops=2,*,optical=.50):
    """Joint seven-parameter projective model plus a vertical right-view nuisance shift."""
    from ..joint import lines
    from scipy.optimize import least_squares
    v0=np.r_[scan.edges,scan.foot[k],scan.roof[k],scan.theta[k],scan.disparity[k],0.]
    state=v0.copy()
    cam=chart.cam
    span=np.ptp(scan.edges)
    d=state[6]
    # Contact edge and top boundary each share one parameter across both walls.
    scale=np.array([1.,1.,1.,1.,1.,1./span,.1,.2])
    for j in range(loops):
        strokes,data=observe(chart,ev,vertices(chart,state),4. if j==0 else 2.7)
        factor=np.sqrt(len(strokes))
        def error(x):
            p=state+x*scale
            shape=vertices(chart,p)
            uv=lines.projection(shape,cam)
            uv[1,:,1]+=p[7]
            line_errors=[o.distance(uv).ravel()/(optical*factor*np.tile(o.spread,2))
                         for o in strokes]
            residual=data.error(shape,cam)*data.inverse_sigma
            return np.concatenate(line_errors+[residual,np.array([p[7]/.45,
                  (p[3]-chart.h*p[6]/chart.B)/max(1.8,.027*v0[3]),
                  (p[6]-d)/.45]),(p[:5]-v0[:5])/3.])
        sol=least_squares(error,np.zeros(8),x_scale="jac",max_nfev=16,
                          loss="soft_l1",f_scale=.82,ftol=1.e-6)
        need(sol.success,"contact_fit_incomplete")
        state=state+sol.x*scale
        need(max(abs(state[:5]-v0[:5]))<6. and abs(state[6]/d-1.)<.08 and
             abs(state[5]-v0[5])<.18 and abs(state[7])<1.2,"escaped_contacts")
    v=vertices(chart,state)
    sizes=lines.basis(v)[1]
    box=measure.geometry(sizes[[1,2,0]],v,cam)
    box["method"]="facets"
    return box,state


def nominees(chart,ev,cols,mode,limit=6):
    """Keep two distinct exterior columns and rank interior fold alternatives."""
    from itertools import combinations
    peaks=uprights.transitions(chart,ev.eyes,cols,mode)
    if len(peaks)<3:return []
    a,b=mode.span
    dm=mode.disparity
    bright=np.array(peaks)
    indexes=np.array(list(combinations(np.argsort(bright[:,0]),3)))
    grid,score=bright[indexes].transpose(2,0,1)
    l,m,r=grid.T
    valid=(m-l>7.)&(r-m>7.)&(r-l>25.)&(r-l<2.1*(b-a)+32.)
    valid&=(l<b)&(r>a)
    col=cols.x[mode.columns]
    overlap=(col>=l[:,None]-4.)&(col<=r[:,None]+4.)
    cover=overlap.mean(1)
    valid&=cover>.55
    span=b-a
    density=np.minimum(1.,(span+9.)/(r-l))
    support=cover**3*density**2*np.power(np.prod(score,1),.36)
    proposals=[]
    for i in np.argsort(-support*valid):
        if not valid[i] or len(proposals)>=limit:break
        proposals.append((grid[i],support[i]))
    return proposals
