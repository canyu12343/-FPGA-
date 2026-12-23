"""Measure a local optical step without resizing or filtering the sensor raster.

Observations are the original integer samples from a rectified eye. A
projected boundary only proposes where to search. Report non-monotone
profiles as unsupported. This is an edge spread on a scene, not a lens MTF.
"""
import numpy as np
import cv2
from scipy.special import ndtr
from ..panels import need


SPAN = np.arange(-7.,8.)
OFFSET = np.arange(-3.25, 3.251, .125)
SIGMA = np.r_[np.arange(.35,1.10,.05),np.arange(1.10,3.65,.1)]
WIDTH = 2.5631031310892007  # inverse Gaussian CDF at .9 minus .1


def dictionary():
    x = ndtr((SPAN-OFFSET[:,None,None])/SIGMA[:,None])
    x -= x.mean(2,keepdims=True)
    scale = np.linalg.norm(x,axis=2).ravel()
    return np.ascontiguousarray(x.reshape(-1,len(SPAN))/scale[:,None]),scale


STEPS, NORM = dictionary()


def profile(samples):
    values = np.asarray(samples, float)
    need(values.ndim==2 and values.shape[1]==len(SPAN) and np.isfinite(values).all(), "edge_samples")
    center = values-values.mean(1,keepdims=True)
    norm = np.maximum(1.e-8, np.linalg.norm(center,axis=1))
    dot = center@STEPS.T
    col = np.argmax(abs(dot),axis=1)
    best = dot[np.arange(len(values)), col]
    contrast = best/NORM[col]
    r2 = (best/norm)**2
    i,j = np.divmod(col,len(SIGMA))
    delta, width = OFFSET[i], SIGMA[j]*WIDTH
    slope = np.sign(contrast)
    # Real objects can have printing just inside or cast shadows outside.
    # Keep only high-contrast near-monotone steps with two observed plateaus.
    ends = slope*(values[:,-3:].mean(1)-values[:,:3].mean(1))
    reverse = np.maximum(0.,-slope[:,None]*np.diff(values,axis=1)).max(1)
    ok = ((ends>18.) & (r2>.94) & (reverse<np.maximum(5.,.15*ends))
          & (abs(delta)<OFFSET[-1]) & (j<len(SIGMA)-1))
    return delta, width, contrast, r2, ok


def positions(image, a, b):
    d = b-a
    size = np.linalg.norm(d)
    if size<7.:
        return None
    n = np.array([d[1],-d[0]])/size
    x = int(np.argmax(abs(n)))
    y = 1-x
    # Sample across the nearest sensor axis at integer tangential locations.
    # Project width onto the normal to remove edge slant; no warp of the eye.
    trim = max(2., .095*abs(d[y]))
    t = np.arange(np.ceil(min(a[y],b[y])+trim),np.floor(max(a[y],b[y])-trim)+1.)
    if not len(t):
        return None
    if len(t)>96:
        t=t[np.linspace(0,len(t)-1,96,dtype=int)]
    expected = a[x]+(t-a[y])*d[x]/d[y]
    sign = np.sign(n[x])
    across = np.rint(expected)[:,None]+sign*SPAN
    cols, rows = (v.astype(int) for v in [across, np.broadcast_to(t[:,None],across.shape)][::1 if x==0 else -1])
    h, w = image.shape
    valid = ((cols>=0)&(cols<w)&(rows>=0)&(rows<h)).all(1)
    if not valid.any():
        return None
    t, expected, rows, cols = t[valid], expected[valid], rows[valid], cols[valid]
    delta, width, contrast, r2, ok = profile(image[rows,cols])
    measured = np.rint(expected)+sign*delta
    xy = np.column_stack((measured,t))[:,::1 if x==0 else -1]
    loc = (measured-expected)*n[x]
    good = ok & (abs(loc)<=2.5)
    return dict(xy=xy, weight=r2, displacement=loc, good=good, width=width*abs(n[x]),
                contrast=contrast, tangent=(t-a[y])/d[y], axis=x)


def arcs(image, vertices):
    poly = np.asarray(vertices,float)
    need(poly.shape==(8,2) and np.isfinite(poly).all(), "projected_cuboid")
    seq = cv2.convexHull(poly.astype("f"), returnPoints=False).ravel()
    for a,b in zip(seq,np.roll(seq,-1),strict=True):
        if int(a^b) not in (1,2,4):
            continue
        samples=positions(image,poly[a],poly[b])
        if samples is not None:
            yield int(a),int(b),samples
