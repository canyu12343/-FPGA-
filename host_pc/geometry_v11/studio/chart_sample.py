"""Current-frame proof near an independently acquired plane.

A proposal is an orientation and a broad field of view, never a coordinate.
The position is one untouched E99 hardware word, with its matching Q6 and
cross-check flags, for the current exposure alone.
"""
from types import SimpleNamespace
import numpy as np
from .. import panels as p
from ..panels import need
from . import patch_witness as witness, chart_search


def fit(data, cam, hypothesis):
    q,c = data[2:]
    n = np.asarray(hypothesis["normal"],float)
    off = hypothesis["distance"]
    lo,hi = np.asarray(hypothesis["bounds"],float)
    need((lo>=0.).all() and (hi<np.array(q.shape[::-1])).all() and min(hi-lo)>=24.,
         "bad_search_bounds")
    a,b,k = chart_search.coeff(cam,n,off)
    x = np.unique(np.rint(np.linspace(lo[0],hi[0],49)).astype(int))
    y = np.unique(np.rint(np.linspace(lo[1],hi[1],37)).astype(int))
    area = np.ix_(y,x)
    code = c[area]
    disp = q[area]/64.
    usable = ((code & 211)==195)&(disp>=2.)&(disp<96.)
    pred = a*x + b*y[:,None] + k
    candidate = usable&(abs(pred-disp)<np.clip(.027*pred,.32,.65))
    need(candidate.sum()>=88 and candidate.sum()>=.60*usable.sum(),"unconfirmed_area")
    row,col = np.nonzero(candidate)
    samples = np.column_stack([x[col],y[row],disp[row,col]])
    normal,distance,noise = p.pencil(samples,cam)
    need(noise<.24 and abs(normal[1])<.55 and normal[2]>.35 and
         np.linalg.norm(normal-n)<.11,"changed_orientation")
    a,b,k = chart_search.coeff(cam,normal,distance)
    plane = a*x+b*y[:,None]+k
    diff = abs(disp-plane)
    good = candidate&(diff<np.clip(.02*disp,.17,.39))
    inside = (np.arange(len(x))[None,:]>=.5*len(x)).astype(int)+2*(
              np.arange(len(y))[:,None]>=.5*len(y)).astype(int)
    need(np.bincount(inside[good],minlength=4).min()>=9,"partial_patch")
    need(good.sum()>=.6*usable.sum() and np.max(abs(pred-plane))<.55,"new_layer")
    return SimpleNamespace(normal=normal,distance=distance,samples=samples)


def locate(data,cam,payload,hypothesis):
    patch = fit(data,cam,hypothesis)
    ref,lo,hi,inv,corr = witness.stereo(data,cam,patch)
    layer_test(data,lo,hi,inv)
    evidence = witness.isolation(data,ref,lo,hi,inv)
    rec = witness.choose(data,cam,payload,ref,lo,hi,inv)
    return dict(record=rec,normal=patch.normal.tolist(),edge_counts=evidence,correlation=corr,
                component=dict(window=np.r_[np.floor(lo),np.ceil(hi)].astype(int).tolist()))


def layer_test(data, lo, hi, plane):
    """Reject a truncated support and a nearer layer crossing either flank.

    The left match domain itself ends at x-d=0. Looking at the left image
    bounds alone accepts a partial graphic when its other eye is clipped.
    Sample along and across the region, using measured disparity ordering.
    """
    q,c = data[2:]
    a,b,k = plane
    for dim in (0,1):
        other = 1-dim
        l,h = lo[dim],hi[dim]
        s,t = lo[other],hi[other]
        pad = int(np.clip(.38*(h-l),18.,42.))
        axis = np.arange(max(0,int(l)-pad),min(q.shape[1-dim],int(h)+pad+1))
        ribs = np.rint(np.linspace(s+.2*(t-s),t-.2*(t-s),17)).astype(int)
        x,y = (axis[None,:],ribs[:,None]) if dim==0 else (ribs[:,None],axis[None,:])
        disp = q[y,x] / 64.
        conf = c[y,x]
        expected = x*a+y*b+k
        valid = ((conf & 18)==2)&(disp>=2.)&(disp<96.)
        same = valid&(abs(disp-expected)<np.clip(.03*expected,.4,.8))
        edge = ((x-disp<=16.)|(x>=629)) if dim==0 else ((y<=10)|(y>=469))
        need(np.mean(np.sum(same&edge,axis=1)>=2)<.30, "truncated_field")
        ahead = valid&(disp-expected > np.maximum(1.,.083*expected))
        # Occluders should occupy adjacent pixels on many scanlines.
        block = ahead[:,2:] & ahead[:,1:-1] & ahead[:,:-2]
        need(np.mean(block.sum(1)>=max(2.,.08*pad))<.36,"nearer_layer")


def eye_test(data, xy, pred):
    """Judge binocular agreement on the measured plane, independent of its four lines."""
    left,right,q,c = data
    x,y = np.rint(xy).astype(int).T
    disp = q[y,x] / 64.
    good = (((c[y,x]&0xd3)==0xc3)&(x-disp>3.)&(disp>=2.)&(disp<96.)&
            (abs(disp-pred)<np.clip(.02*pred,.25,.55)))
    need(good.sum()>=45,"weak_plane")
    x,y,d = x[good],y[good],disp[good]
    j = x-d
    i = j.astype(int)
    u = left[y,x].astype(float)
    v = right[y,i]*(1.-(j-i))+right[y,i+1]*(j-i)
    u -= u.mean()
    v -= v.mean()
    x2,y2 = u@u, v@v
    if max(x2,y2) < len(u)*16.:
        return
    need(min(x2,y2) > .08*max(x2,y2) and
         (u@v) > .48*np.sqrt(x2*y2),"inconsistent_images")


def confirm(data,cam,face):
    poly = np.asarray(face["left"],float)
    n = np.asarray(face["normal"],float)
    off = n@face["xyz"]
    rel = chart_search.coeff(cam,n,off)
    layer_test(data,poly.min(0),poly.max(0),rel)
    i = np.linspace(.09,.91,32)[None,:,None]
    j = np.linspace(.09,.91,24)[:,None,None]
    xy = ((1.-j)*((1.-i)*poly[0]+i*poly[1])+j*((1.-i)*poly[3]+i*poly[2]))
    xy = np.rint(xy.reshape(-1,2))
    eye_test(data,xy,xy@rel[:2]+rel[2])
    return face
