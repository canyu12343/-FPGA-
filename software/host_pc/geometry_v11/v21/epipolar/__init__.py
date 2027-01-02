"""Measure coherent vertical mismatch only. No image or depth corrections.

Image-coordinate sign convention: positive means lower on the *right* eye.
The existing horizontal Q6 is a nuisance estimate. Use an independent
two-dimensional track and a separate exposure of the other time half.
Neither a warning nor a small vertical shift certifies metric distance.
"""
from dataclasses import dataclass
import cv2
import numpy as np

from ...panels import need
from ...quality import row_error
from udp_contest_v9 import reliable, DTYPE


def frame_check(f):
    need(type(f) is np.ndarray and f.shape in ((480,640),(720,1280)) and
         f.dtype==DTYPE and not f.flags.writeable and f.flags.c_contiguous,
         'readonly_native_frame')


def optic(f,phase):
    """Measure disjoint VGA and HD patches with the existing 11x11 fit.

    HD is tiled with overlap for the disparity margin. Assign each ray to
    only one tile by the right-eye projection, preserving x and y locations.
    """
    h,w = f.shape
    if w==640:
        return row_error.estimate(f['left'],f['right'],f['disp_q'],f['conf'],phase)[:,:3]
    out = []
    for ox,x0,x1 in ((0,0,480),(400,480,830),(640,830,w)):
        for oy,y0,y1 in ((0,0,360),(240,360,h)):
            rect = f[oy:oy+480,ox:ox+640]
            local_phase = ((phase[0]-ox)%12,(phase[1]-oy)%12)
            r = row_error.estimate(rect['left'],rect['right'],rect['disp_q'],
                                   rect['conf'],local_phase)[:,:3].copy()
            r[:,0] += ox
            r[:,1] += oy
            out.append(r[(r[:,0]>=x0)&(r[:,0]<x1)&(r[:,1]>=y0)&(r[:,1]<y1)])
    return np.vstack(out)


def tracks(f, limit=1800):
    """Check optical-flow features in both directions, starting from native Q6."""
    h,w = f.shape
    left,right = f['left'].copy(),f['right'].copy()
    q,conf = f['disp_q'],f['conf']
    mask = reliable(q,conf) & (q>128)
    mask[:11]=mask[-11:]=False
    mask[:,:11]=mask[:,-11:]=False
    xy = cv2.goodFeaturesToTrack(left,limit,.008,8.,mask=mask.view('u1'),blockSize=7)
    empty = np.empty((0,3))
    if xy is None:
        return empty
    a = xy.reshape(-1,2)
    u,v = np.rint(a).astype(int).T
    pred = a.copy()
    pred[:,0] -= q[v,u].astype('f')/64.
    keep = pred[:,0]>=11.
    a,pred = a[keep],pred[keep]
    if not len(a):
        return empty
    options = dict(winSize=(15,15),maxLevel=0,
                   criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT,24,.003),
                   flags=cv2.OPTFLOW_USE_INITIAL_FLOW)
    b,ok,err = cv2.calcOpticalFlowPyrLK(left,right,a,pred.copy(),**options)
    active = (ok.ravel()!=0)&np.isfinite(b).all(1)&(abs(pred[:,0]-b[:,0])<1.)&(
        abs(a[:,1]-b[:,1])<1.5)&(b[:,0]>10.)&(err.ravel()<16.)
    a,b = a[active],b[active]
    if not len(a):
        return empty
    back,ok,err = cv2.calcOpticalFlowPyrLK(right,left,b,a.copy(),**options)
    use = (ok.ravel()!=0)&(err.ravel()<16.)&(np.linalg.norm(back-a,axis=1)<.22)
    return np.column_stack((b[use],b[use,1]-a[use,1])).astype(float)


def cells(points,shape):
    """Median of each 80px spatial cell. More printed ink earns no extra votes."""
    h,w = shape
    need(h%80==0 and w%80==0 and points.ndim==2 and points.shape[1]==3 and
         np.isfinite(points).all() and (points[:,:2]>=0.).all()
         and (points[:,:2] < (w,h)).all(),'invalid_row_samples')
    x,y = (points[:,:2]//80).astype(int).T
    key = x+(w//80)*y
    blocks = []
    for k in np.unique(key):
        selected = points[key==k]
        if len(selected)>=3:
            blocks.append([k%(w//80), k//(w//80),np.median(selected[:,2])])
    return np.array(blocks,float).reshape(-1,3)


@dataclass(frozen=True)
class Audit:
    status: str
    shift: float | None
    optical: int
    tracked: int
    tiles: int
    method_gap: float | None
    scatter: float | None
    residual_hold: float | None
    held_tiles: int

    @property
    def review(self):
        return self.status=='coherent_vertical'


def decide(training,held):
    """Never mix held-out tiles back into the numerical shift.

    Test a common offset, not an affine warp. Spatial variation or a local
    texture can trigger diagnostic refusal. No calibration is generated.
    """
    a,b = training
    def coverage(c):
        return (len(c)>=6 and np.ptp(c[:,0])>=2 and np.ptp(c[:,1])>=2)
    count = 0
    gap = spread = err = None
    x,y = held
    def result(status,dy=None):
        return Audit(status,dy,len(a),len(b),count,gap,spread,err,min(len(x),len(y)))
    if not all(coverage(v) for v in (a,b,x,y)):
        return result('too_little_texture')
    # Each frame uses non-overlapping exposures, with a second pixel phase
    # for the template. The two modalities have independent correspondences.
    keys = [{tuple(row[:2]):row[2] for row in v} for v in (a,b)]
    common = sorted(keys[0].keys() & keys[1].keys())
    count = len(common)
    if count<6:
        return result('disjoint_texture')
    pairs = np.array([[table[key] for table in keys] for key in common])
    gap = float(np.median(abs(pairs[:,0]-pairs[:,1])))
    center = float(np.median(pairs))
    spread = float(np.median(abs(pairs-center)))
    err = float(max(np.median(abs(s[:,2]-center)) for s in (x,y)))
    if gap>.12 or spread>.10:
        return result('spatial_or_method_conflict')
    if err>.14:
        return result('time_conflict')
    if abs(center)>.85:
        return result('large_mismatch')
    return result('coherent_vertical' if abs(center)>=.15 else 'small_vertical',center)


def scan(a,b):
    """Caller provides two genuinely different exposures of an immobile scene."""
    frame_check(a)
    frame_check(b)
    need(a.shape==b.shape and not np.shares_memory(a,b) and
         all(not np.array_equal(a[k],b[k]) for k in ('raw_left','raw_right')),
         'independent_exposures_needed')
    def samples(f,phase):
        return cells(optic(f,phase),f.shape),cells(tracks(f),f.shape)
    return decide(samples(a,(0,0)),samples(b,(6,6)))
