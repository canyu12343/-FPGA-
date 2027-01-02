"""Read-only horizontal disparity diagnostic from independent sheet poses.

Separate a constant offset from a multiplicative baseline/print-scale term.
No box sizes, estimated cuboids, stereo matches, measured ranges or prior
poses are accepted as input. This cannot update a mapping or a calibration.
"""
from dataclasses import dataclass
import cv2
import numpy as np

from ...panels import need
from . import _camera,_grid,_intrinsic,detect


@dataclass(frozen=True)
class Audit:
    offset_px: float
    slope_error: float
    lever_px: float
    check_px: float
    status: str
    metric_authorized = False
    calibration_changed = False


def _depth(obs,xyz,cam):
    k = _intrinsic(cam,0)
    left,right = obs
    ok,r,t = cv2.solvePnP(xyz,left,k,None,flags=cv2.SOLVEPNP_ITERATIVE)
    need(ok,'bad_resection')
    rot,_ = cv2.Rodrigues(r)
    z = xyz@rot[2]+t[2,0]
    need(z.min()>0. and rot[1,2]>.45,'not_on_floor')
    pred,_ = cv2.projectPoints(xyz,r,t,k,None)
    error = np.linalg.norm(pred[:,0]-left,axis=1)
    need(np.sqrt(np.mean(error*error))<.25 and error.max()<.75,'bad_resection')
    rays = cam['fx']*cam['baseline_mm']/z
    d = (left-right)[:,0]-cam['d_cx']
    delta = d-rays
    need(np.min(d)>0. and np.max(abs((left-right)[:,1]))<.45 and
         np.median(abs(delta-np.median(delta)))<.10,'unstable_stereo')
    return float(np.median(rays)),float(np.median(delta))


def _samples(pair,cam):
    need(type(pair) in (list,tuple) and len(pair)==2,'two_eyes_required')
    return tuple(detect(im,cam) for im in pair)


def _estimate(points,cam,pitch_mm):
    # The first two positions define the intercept. A third distinct range
    # is reserved exclusively to challenge the predicted disparity residual.
    xyz = _grid(pitch_mm)
    (x0,y0),(x1,y1),(x2,y2) = [_depth(sample,xyz,cam) for sample in points]
    lever = x0-x1
    need(abs(lever)>8. and min(x0,x1)+1.<x2<max(x0,x1)-1.,'short_lever')
    slope = (y0-y1)/lever
    offset = y0-slope*x0
    check = y2-(slope*x2+offset)
    need(np.isfinite([slope,offset,check]).all(),'invalid_line')
    if abs(check)>.06:
        verdict = 'inconsistent_witness'
    elif abs(slope)>.004:
        verdict = 'check_pitch_or_baseline'
    elif abs(offset)>.65:
        verdict = 'calibration_outside_range'
    elif abs(offset)<.10:
        verdict = 'no_action'
    else:
        verdict = 'check_horizontal_offset'
    return Audit(offset,slope,abs(lever),check,verdict)


def inspect(near,far,witness,camera,cell_mm):
    """The only public input is the empty-site stereo image triplet."""
    cam = dict(_camera(camera))
    observations = [_samples(p,cam) for p in (near,far,witness)]
    return _estimate(observations,cam,cell_mm)
