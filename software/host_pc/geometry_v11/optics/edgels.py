"""Paired image evidence along cuboid edges, including foreshortened ridges.

A nearly tangential face can project two edges less than a blur width apart.
Do not discard the entire top outline and do not count the blur twice. Use
one uncertain centre observation, with uncertainty increasing with the gap.
"""
from dataclasses import dataclass
import numpy as np
from ..panels import need
from ..joint import lines


@dataclass
class Edges:
    edges: np.ndarray
    partner: np.ndarray
    target: np.ndarray
    spread: np.ndarray
    contrast: np.ndarray
    count: int

    def project(self, uv, jac):
        # Each line gets a private pair of endpoints. A merged observation
        # acts only on their average, never as two independent constraints.
        def lift(arr):
            return .5*(arr[:,self.partner[:,0]]+arr[:,self.partner[:,1]])
        return lift(uv),lift(jac)


def outline(corners, cam):
    uv = lines.projection(corners, cam)
    used = set()
    seg, widths = [], []
    vis = lines.visible(corners, cam)
    for i,j,outer in sorted(vis):
        if (i,j) in used:
            continue
        a = uv[:,i]
        diff = uv[:,j]-a
        axis = diff[:,[1,0]]*[-1.,1.]/np.maximum(1.e-5, np.linalg.norm(diff,axis=1,keepdims=True))
        if np.min(np.linalg.norm(diff, axis=1)) < 7.:
            continue
        best = (0.,i,j)
        for p,q,rim in vis:
            if (i,j)==(p,q) or i^j!=p^q or i^p not in (1,2,4) or (p,q) in used:
                continue
            v = uv[:,[p,q]]-uv[:,[i,j]]
            # Shared silhouette must also overlap in the tangential direction.
            if np.max(np.linalg.norm(v,axis=2)) > .5*np.linalg.norm(diff,axis=1).min():
                continue
            width = np.max(abs(np.einsum("ijk,ik->ij",v,axis)))
            if width < 3.2 and (best[1]==i or width<best[0]):
                best = (float(width),p,q)
        gap,p,q = best
        used.update([(i,j),(p,q)])
        seg += [(i,p),(j,q)]
        widths.append((gap,1. if outer or p!=i else 0.,float(i!=p)))
    need(len(seg)>=6, "few_visible_edges")
    partner = np.array(seg, int)
    gap, border, mixed = np.array(widths).T
    return .5*(uv[:,partner[:,0]]+uv[:,partner[:,1]]), partner, gap, border, mixed


def profiles(eyes, uv, radius, count=41):
    lo, hi = uv[:,::2], uv[:,1::2]
    span = hi-lo
    length = np.linalg.norm(span, axis=2)
    normal = span[:,:,[1,0]]*[-1.,1.]/np.maximum(1., length[:,:,None])
    t = np.linspace(.07,.93,count)
    points = lo[:,:,None]+t[:,None]*span[:,:,None]
    offsets = np.arange(-radius-2.,radius+2.1,.5)
    locations = points[:,:,:,None]+normal[:,:,None,None]*offsets[:,None]
    signal = np.array([lines.sample(im,xy) for im,xy in zip(eyes,locations,strict=True)])
    h,w = eyes[0].shape
    valid = np.all((locations>1.) & (locations<[w-2.,h-2.]),axis=(0,3,4))
    # A symmetric derivative prevents a preferred direction along the line.
    # Pairing uses signed contrast, and both eyes must support the same edge.
    deriv = (.75*(signal[...,5:-3]-signal[...,3:-5])+
             .5*(signal[...,6:-2]-signal[...,2:-6])+
             .25*(signal[...,7:-1]-signal[...,1:-7]))
    return points, normal, t, valid, deriv, offsets[4:-4], length.min(axis=0)


def trace(deriv, valid, x, t, radius):
    # One coarse polarity and slope, followed by two local response centres.
    # Integrate clipped support over a bank of line angles, not the single
    # strongest background feature. Nearby weak edges must have spatial extent.
    a,b = deriv
    paired = np.sign(a)*np.minimum(abs(a),abs(b))*(a*b>0.)
    p = np.clip(paired/14.,-1.,1.)*valid[:,:,None]
    polarity = np.stack([np.maximum(0.,p),np.maximum(0.,-p)],axis=1)
    slope = np.array([-2.5,-1.25,0.,1.25,2.5])
    dx = np.rint((t-.5)*slope[:,None]/.5).astype(int)
    ix = np.arange(x.size)[None,None,:]+dx[:,:,None]
    # The ends of a tilted line may leave the search support.
    mask = (ix>=0)&(ix<x.size)
    m = np.arange(len(t))[None,:,None]
    response = polarity[:,:,m,ix.clip(0,x.size-1)]*mask
    prior = np.exp(-.5*((x[None,:]/(.70*radius))**2+(slope[:,None]/2.8)**2))
    scores = response.mean(axis=3)*prior
    winner = np.argmax(scores.reshape(len(p),-1), axis=1)
    pl, til, off = np.unravel_index(winner,scores.shape[1:])
    pred = x[off,None]+slope[til,None]*(t-.5)
    sign = (1.-2.*pl)[None,:,None,None]
    agree = abs(x-pred[:,:,None]) <= 2.
    intensity = deriv*sign
    a,b = intensity
    strength = (np.minimum(a,b)*agree).max(-1)
    local = np.maximum(intensity,0.)*agree
    # Local derivative centroids are less sensitive to a single saturated
    # transition than a three-point interpolation of the brightest pixel.
    weights = local**2
    offset = (weights@x)/np.maximum(1.e-7,weights.sum(-1))
    active = (valid & (strength>4.) & (abs(offset[0]-offset[1])<1.1) &
              (abs(offset.mean(0)-pred)<1.4))
    precision = active*np.minimum(1.,strength/18.)
    return offset, active, precision


def extract(eyes, vertices, cam, radius=5.):
    uv, pairs, gap, outer, mixed = outline(vertices,cam)
    center, normal, t, valid, deriv, x, length = profiles(eyes,uv,radius)
    shift, good, quality = trace(deriv,valid,x,t,radius)
    enabled = (good.mean(1)>=.35)&(quality.mean(1)>.16)
    need(int(enabled.sum())>=4, "insufficient_stereo_outline")
    a,b = np.nonzero(good&enabled[:,None])
    relative = shift[:,a,b,None]
    target = center[:,a,b]+relative*normal[:,a]
    # One line contributes only a limited number of independent measurements.
    # Largely coincident edges share a common point spread function.
    effective = np.minimum(16.,length/8.)
    sigma = np.hypot(np.where(outer,.5,.8), mixed*(gap*.42+.2))
    spread = sigma[a]*np.sqrt(len(t)/(effective[a]*quality[a,b]))
    edges = np.column_stack([a*2,a*2+1])
    return Edges(edges,pairs,target,spread,quality.mean(1),int((mixed*enabled).sum()))
