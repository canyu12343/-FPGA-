"""Anonymous static background candidates. No labels, previous fits or filenames.

Use only to propose a search area. All metric pixels remain on the original
camera lattice. The stereo solver must independently confirm the suggestion.
"""
from dataclasses import dataclass

import cv2
import numpy as np

from ...panels import need


def small(eyes):
    need(len(eyes) == 2 and eyes[0].shape in ((480,640),(720,1280))
         and all(x.ndim == 2 and x.shape == eyes[0].shape and x.dtype == np.uint8
                 for x in eyes), 'invalid_eyes')
    h,w = eyes[0].shape
    out = tuple(cv2.resize(x, (w//2,h//2), interpolation=cv2.INTER_AREA) for x in eyes)
    for a in out:
        a.flags.writeable = False
    return out


@dataclass(frozen=True, eq=False)
class Context:
    eyes: tuple
    n: np.ndarray
    h: float
    score: float
    camera: tuple

    @classmethod
    def build(cls,s,ev):
        above,ground = s.foreground(*ev.observed)
        # Dense raised surfaces penalise a candidate. Sparse speckle,
        # unmeasured rays and uncertain returns are not evidence of a floor.
        raised = cv2.blur(above.astype('f4'), (13,13)) > .35
        count = np.count_nonzero(ground)
        quality = (count - np.count_nonzero(raised)) / ground.size
        return cls(small(ev.eyes), s.n.copy(), s.h, float(quality),
                   tuple(s.cam[k] for k in ('fx','fy','cx','cy','d_cx','baseline_mm')))

    def compatible(self,other):
        return (self is not other and self.camera == other.camera
                and self.eyes[0].shape == other.eyes[0].shape
                and .94 < self.h/other.h < 1./.94
                and self.n @ other.n > np.cos(np.deg2rad(3.)))


def border(shape):
    h,w = shape
    y,x = np.ogrid[:h,:w]
    return ((x < .20*w) | (x > .80*w) | (y < .14*h) | (y > .86*h))


def witnesses(a,b,rim):
    # Estimate a rigid image shift and roll from the perimeter. Reject
    # transactions supported by just one printed face in the middle.
    h,w = a.shape
    pts = cv2.goodFeaturesToTrack(a, 240, .002, 6, mask=rim.astype('u1'),
                                 blockSize=5)
    if pts is None or len(pts)<9:
        return None
    flow = dict(winSize=(17,17),maxLevel=2,
                criteria=(cv2.TERM_CRITERIA_EPS|cv2.TERM_CRITERIA_COUNT,20,.03))
    nxt,ok,_ = cv2.calcOpticalFlowPyrLK(a,b,pts,None,**flow)
    back,backok,_ = cv2.calcOpticalFlowPyrLK(b,a,nxt,None,**flow)
    accepted = ((ok & backok).ravel()!=0) & (np.linalg.norm((pts-back)[:,0],axis=1)<.65)
    u = pts[accepted,0,:]
    v = nxt[accepted,0,:]
    if len(u)<8:
        return None
    m,keep = cv2.estimateAffinePartial2D(u, v, method=cv2.RANSAC, maxIters=350,
                                       ransacReprojThreshold=1.4, refineIters=8)
    if m is None or not np.isfinite(m).all():
        return None
    broad = u[keep.ravel()!=0]
    if (len(broad)<8 or np.ptp(broad[:,0])<.45*w or np.ptp(broad[:,1])<.22*h
            or abs(np.linalg.det(m[:,:2])-1.)>.04 or abs(m[0,1])>.085):
        return None
    return m


def corners(shape):
    h,w = shape
    return np.array([[0,0,1],[w,0,1],[0,h,1],[w,h,1]],float)


def transform(query, prior):
    need(len(query)==len(prior)==2 and
         all(x.shape==query[0].shape for x in (*query,*prior)), 'mixed_reference_shape')
    h,w = query[0].shape
    rim = border((h,w))
    fit = [witnesses(a,b,rim) for a,b in zip(query,prior)]
    need(all(m is not None for m in fit), 'insufficient_static_features')
    uv = corners(rim.shape)
    gap = np.linalg.norm(uv@(fit[0]-fit[1]).T,axis=1)
    steps = np.linalg.norm(uv@np.mean(fit,axis=0).T-uv[:,:2],axis=1)
    need(gap.max() <= 2.2 and steps.max()<.11*w,'different_background')
    return fit


def compare(query,reference,warp):
    """Score differences in the original query geometry, no material priors."""
    h,w = query.shape
    # Use only pixels sampled inside the reference. Account for changes
    # in global exposure before looking at shadows and local texture.
    rim = border((h,w))
    y,x = np.ogrid[:h,:w]
    mask = np.ones((h,w),bool)
    for i,n in enumerate((w,h)):
        coord = x*warp[i,0]+y*warp[i,1]+warp[i,2]
        mask &= (coord>3.) & (coord<n-4.)
    a = query.astype('f4')
    b = cv2.warpAffine(reference,warp,(w,h),flags=cv2.WARP_INVERSE_MAP|cv2.INTER_LINEAR,
                       borderMode=cv2.BORDER_REFLECT101).astype('f4')
    pix = (mask & rim).ravel().nonzero()[0][::7]
    need(len(pix)>300,'no_overlap')
    s = b.ravel()[pix]
    t = a.ravel()[pix]
    # Huber fit in luminance. Mask is fixed before the search.
    gain, gap = 1., float(np.median(t-s))
    for _ in range(4):
        d = t-gain*s-gap
        huber = np.minimum(1.,6./np.maximum(abs(d),.1))
        base = np.column_stack((s,np.ones(len(s))))
        eq = base.T*huber
        mat = eq@base
        mat[0,0] += 16.*len(pix)
        rhs = eq@t
        rhs[0] += 16.*len(pix)
        gain, gap = map(float,np.linalg.solve(mat,rhs))
    need(.65<gain<1.55 and abs(gap)<60.,'unrelated_exposure')
    b *= gain
    b += gap
    err = np.maximum(a-cv2.dilate(b,None),cv2.erode(b,None)-a)
    residual = abs(t-gain*s-gap)
    mad = float(np.median(residual))
    need(mad<10. and np.mean(residual<14.)>.60,'unstable_background')
    # A relaxed neighborhood allows subpixel drift of floor texture.
    score = cv2.blur((err>max(6.,2.8*mad)).astype('f4'),(5,5))
    score[~mask] = 0.
    return score, mad


def difference(current,other):
    motion = transform(current,other)
    paired = [compare(a,b,m) for a,b,m in zip(current,other,motion)]
    return tuple(v[0] for v in paired), float(max(v[1] for v in paired))


def select(q,pool):
    choices = sorted((k for k in pool if q.compatible(k)),key=lambda x:-x.score)
    need(choices, 'no_station_peer')
    # Do not use the subsequent fit or its confidence to choose a reference.
    for k in choices[:4]:
        try:
            diff,error = difference(q.eyes,k.eyes)
            return diff, dict(photometric_error=error)
        except (ValueError, np.linalg.LinAlgError, cv2.error):
            continue
    need(False, 'no_clean_reference')
