"""Independent initialization without a fitted support plane.

A candidate up direction follows from nearly upright image segments in
both rectified eyes. A column of native depths on an upright face has
almost constant gravity-aligned disparity. Its lower end votes for a
possible contact height. This is an initialization, not a recovered floor,
and must never be used for a ground distance or calibration update.
"""
from dataclasses import dataclass
import cv2
import numpy as np
from .. import panels, burst
from ..panels import need
from ..field_lab import solve
from ..joint import inference
from . import bootstrap, native


@dataclass(frozen=True)
class Pole:
    normal: np.ndarray
    count: tuple
    rms_px: float
    span: float
    pitch_sigma: float


def verticals(image, cam, eye):
    output = cv2.createLineSegmentDetector(cv2.LSD_REFINE_STD).detect(image)[0]
    need(output is not None, "no_line_support")
    x,y,u,v = output[:,0,:].astype(float).T
    keep = (abs(y-v)>20.) & (abs(x-u)<.58*abs(v-y))
    need(keep.sum()>=2, "no_vertical_segments")
    starts = np.column_stack((x[keep]+eye*cam["d_cx"], y[keep]))
    ends = np.column_stack((u[keep]+eye*cam["d_cx"], v[keep]))
    n = np.cross(panels.rays(starts,cam), panels.rays(ends,cam))
    n /= np.linalg.norm(n,axis=1,keepdims=True)
    length = np.minimum(140.,abs(y[keep]-v[keep]))
    # Bound the pairwise vote even in densely printed scenes.
    idx = np.argsort(-length,kind="stable")[:112]
    return n[idx], length[idx], .5*(starts[idx,0]+ends[idx,0])


def direction(eyes,cam):
    segments = [verticals(img,cam,i) for i,img in enumerate(eyes)]
    norm, sizes, x = [np.concatenate(values) for values in zip(*segments,strict=True)]
    eye = np.repeat([0,1],[len(v[0]) for v in segments])
    keep = abs(norm[:,1])<.45
    n,w,x,eye = norm[keep], np.minimum(95.,sizes[keep]), x[keep], eye[keep]
    need(len(n)>=6, "sparse_verticals")
    i,j = np.triu_indices(len(n),1)
    trial = np.cross(n[i],n[j])
    trial = trial[abs(trial[:,1])>.054]
    trial *= -1./trial[:,1,None]
    # Upright parcels and a roughly level crossbar are the operating domain.
    trial = trial[(abs(trial[:,0])<.16)&(trial[:,2]<.12)&(trial[:,2]>-.91)]
    need(len(trial), "unsupported_up_direction")
    scale = np.maximum(.008,1./w)
    merit = []
    for start in range(0,len(trial),384):
        e = trial[start:start+384]@n.T/scale
        merit.append((1./(1.+e*e))@(w**1.3))
    up = trial[np.argmax(np.concatenate(merit))]
    design = n[:,[0,2]]
    for _ in range(6):
        diff = (n@up)/scale
        weight = w**1.4/(1.+diff**2)**2
        sx,_,rank,_ = np.linalg.lstsq(design*weight[:,None], n[:,1]*weight, rcond=None)
        need(rank==2, "degenerate_up_direction")
        up = np.array([sx[0],-1.,sx[1]])
    normal = panels.unit(up)
    residual = (n@normal)*w
    ok = abs(residual)<1.5
    counts = tuple(int(((eye==v)&ok).sum()) for v in (0,1))
    need(min(counts)>=2 and ok.sum()>=6,"one_eye_up")
    span = float(np.ptp(x[ok]))
    need(span>=.065*cam["fx"], "parallel_verticals")
    rms = float(np.sqrt(np.average(residual[ok]**2,weights=w[ok])))
    # Sensitivity to pixel error. Repeated edges are correlated, so this
    # must not be reported as calibrated angular uncertainty.
    j = design[ok]*w[ok,None]
    gram = j.T@j
    need(np.linalg.cond(gram)<1.e5, "weak_vertical_intersection")
    sigma = np.sqrt(np.linalg.inv(gram)[1,1])*max(.3,rms)
    return Pole(normal,counts,rms,span,float(np.degrees(sigma)))


@dataclass(frozen=True)
class Beams:
    x: np.ndarray
    inverse: np.ndarray
    low: np.ndarray
    high: np.ndarray
    counts: np.ndarray


def tracks(chart, q, valid):
    """Group aligned rays by column and logarithmic inverse range.

    A local maximum must have real vertical support, not simply two
    isolated measurements. Labels are private to this one exposure.
    """
    v,u = np.nonzero(valid)
    need(len(u)>=100, "no_upright_returns")
    x,y,a = chart.chart(np.column_stack((u,v)),q[v,u]/64.)
    col = np.floor(x/3.).astype(int)+192
    row = np.rint(np.log(np.maximum(a,1.)/2.)*160.).astype(int)
    sel = (col>0)&(col<383)&(a>3.8)&(a<96.)
    key = row[sel]*384+col[sel]
    y,x,a = y[sel],x[sel],a[sel]
    grid = (704,384)
    pixels = np.bincount(key,minlength=np.prod(grid)).reshape(grid).astype("f")
    count = cv2.boxFilter(pixels,-1,(1,7),normalize=False)
    kernel = cv2.getGaussianKernel(11,2.25,cv2.CV_32F)
    strength = cv2.sepFilter2D(pixels,-1,np.ones(1,"f"),kernel)
    window = cv2.dilate(strength,np.ones((13,1),"u1"))
    hot = (count>=10)&(strength==window)
    # Collapse adjacent equal peaks before assigning rays to windows.
    hot[1:] &= ~hot[:-1].copy()
    iy,ix = np.nonzero(hot)
    need(len(iy)>=8, "insufficient_occupied_columns")
    labels = np.zeros(grid,"f")
    labels[iy,ix] = np.arange(1,len(iy)+1)
    nearest = cv2.dilate(labels,np.ones((7,1),"u1")).astype(int).ravel()[key]-1
    keep = nearest>=0
    idx,y,a,x = nearest[keep], y[keep], a[keep], x[keep]
    order = np.lexsort((y,idx))
    cnt = np.bincount(idx,minlength=len(iy))
    start = np.cumsum(cnt)-cnt
    ok = cnt>=10
    cnt,start = cnt[ok],start[ok]

    def percentile(frac):
        return y[order[start+np.int32(frac*(cnt-1)+.5)]]

    lo,mid,hi = percentile(.05),percentile(.5),percentile(.95)
    spread = hi-lo
    solid = ((spread>15.) & (np.maximum(mid-lo,hi-mid)<.84*spread) & (cnt>.25*spread))
    disp = np.bincount(idx,weights=a,minlength=len(iy))[ok]/cnt
    pos = np.bincount(idx,weights=x,minlength=len(iy))[ok]/cnt
    need(8<=solid.sum()<=1800, "ambiguous_upright_scene")
    return Beams(pos[solid],disp[solid],lo[solid],hi[solid],cnt[solid])


def proposals(beams, baseline, limit=2):
    """Each beam votes softly for the height of a possible common base."""
    heights = beams.high*baseline/beams.inverse
    weights = np.minimum(beams.counts,75)**.45*np.minimum(beams.high-beams.low,75.)**.60
    scores = np.empty(len(heights))
    for start in range(0,len(heights),128):
        key = slice(start,start+128)
        delta = (heights[key,None]-heights)*beams.inverse/(7.*baseline)
        scores[key] = np.maximum(0.,1.-delta**2)**2@weights
    hypotheses = []
    for i in np.argsort(-scores):
        height = heights[i]
        if height<=0 or any(abs(height-s[0])<.075*height for s in hypotheses):
            continue
        members = abs(heights-height)*beams.inverse/baseline<8.
        if members.sum()<8 or np.ptp(beams.x[members])<25.:
            continue
        hypotheses.append((float(height),int(members.sum()),float(scores[i])))
        if len(hypotheses)>=limit:
            break
    need(hypotheses,"no_contact_vote")
    return hypotheses


def contacts(chart,eyes,beams,limit=2):
    """Look for coincident bottom edges at the observed depth of each column.

    A 5--95% span predicts a starting foot. It cannot create an optical
    edge in either image. The two cameras must agree in sign.
    """
    b = beams
    span = b.high-b.low
    pred = b.high+span/18.
    heights = pred*chart.B/b.inverse
    positive = heights[(heights>0.) & (heights<3500.)]
    need(len(positive)>=8,"no_feet")
    stride = max(1.,2.*chart.B/max(18.,np.percentile(b.inverse,85)))
    stop = min(3500.,np.percentile(positive,95)+60.)
    levels = np.arange(30.,stop,stride)
    need(len(levels)>=2,"no_levels")
    # Process levels in bounded blocks. Smoothing follows the complete sweep.
    mass = np.minimum(b.counts,100.)**.42*np.minimum(span,120.)**.72
    slope = np.clip(.24*span,3.,14.)
    scores,counts = [],[]
    for start in range(0,len(levels),128):
        part = levels[max(0,start-5):start+133]
        y = part[:,None]*b.inverse/chart.B
        distance = y-pred
        near = np.exp(-.5*(distance/slope)**2)
        i,j = np.nonzero((distance>-15.)&(distance<30.))
        points = np.zeros_like(y)
        for f in range(0,len(i),30000):
            row,col = i[f:f+30000],j[f:f+30000]
            x,v,d = b.x[col], y[row,col], b.inverse[col]
            delta = []
            for eye,im in enumerate(eyes):
                above,k = chart.sample(im,x,v-1.5,d,eye)
                below,l = chart.sample(im,x,v+1.5,d,eye)
                delta.append((below-above)*k*l)
            a,z = delta
            points[row,col] = np.minimum(1.,np.minimum(abs(a),abs(z))/20.)*(a*z>0.)
        smoothed = cv2.GaussianBlur(points,(1,11),1.85)
        sub = slice(None if start==0 else 5,128 if start==0 else 133)
        scores.append((((.09+.91*smoothed)*near)@mass)[sub])
        counts.append(((smoothed*near)>.13).sum(1)[sub])
    score = np.concatenate(scores)
    counts = np.concatenate(counts)
    peaks = (score[1:-1]>score[:-2]) & (score[1:-1]>=score[2:])
    candidates = np.flatnonzero(peaks)+1
    items = []
    for k in candidates[np.argsort(-score[candidates])]:
        if counts[k]<5 or any(abs(levels[k]-s[0])<.07*levels[k] for s in items):
            continue
        if items and score[k]<.75*items[0][2]:
            break
        items.append((float(levels[k]),int(counts[k]),float(score[k])))
        if len(items)>=limit:
            break
    need(items,"no_binocular_base")
    return items


def discover(evidence, frames, cam, *, limit=2, optical=True):
    pole = direction(evidence.eyes,cam)
    chart = native.Chart((pole.normal,1.),cam)
    tracks_ = tracks(chart,*evidence.observed)
    starts = (contacts(chart,evidence.eyes,tracks_,limit) if optical else
              proposals(tracks_,chart.B,limit))
    found = []
    for height,num,score in starts:
        local = native.Chart((pole.normal,height),cam)
        top = solve.shot(lambda: bootstrap.lid(local,evidence))
        walls = solve.shot(lambda: bootstrap.pairs(local,evidence,frames))
        chosen = inference.select(solve.combine(dict(reason="no_reference"),top),walls)
        found.append((local,chosen,dict(roof=top,side=walls,votes=num,mass=score)))
    return pole,found


def initialize(frames,cam):
    motion = burst.check([(v["raw_left"].copy(),v["raw_right"].copy()) for v in frames])
    need(motion<=1., "moved_surface")
    return discover(native.Evidence(frames),frames,cam)
