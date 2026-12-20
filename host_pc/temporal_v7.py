"""Motion veto for explicitly static, ordered, rectified stereo bursts."""
import numpy as np
import cv2


def static_pair(frames, *, max_shift=.35, max_tile=6.):
    if len(frames)!=8:
        raise ValueError("need_eight_pairs")
    a=np.asarray(frames)
    if a.ndim!=4 or a.shape[1]!=2 or a.dtype!=np.uint8:
        raise ValueError("expected_uint8_N2HW")
    h,w=a.shape[2:]
    win=cv2.createHanningWindow((w,h),cv2.CV_32F)
    worst=[0.,0.]
    for eye in range(2):
        ref=a[0,eye].astype('f')
        for pair in a[1:]:
            img=pair[eye].astype('f')
            delta=img-ref
            offset=np.median(delta)
            if abs(offset)>4:
                raise ValueError("exposure_step")
            residual=np.abs(delta-offset)
            local=float(cv2.resize(residual,(min(20,w),min(15,h)),interpolation=cv2.INTER_AREA).max())
            if local>max_tile:
                raise ValueError("local_motion")
            (dx,dy),strength=cv2.phaseCorrelate(ref.copy(),img.copy(),win)
            shift=float(np.hypot(dx,dy))
            if not np.isfinite(shift) or strength<.25 or shift>max_shift:
                raise ValueError("global_motion")
            worst=[max(worst[0],shift),max(worst[1],local)]
    trimmed=np.sort(a,axis=0)[1:-1]
    return np.rint(trimmed.mean(axis=0)).astype('uint8'),worst


def fuse_depth(frames, depths, *, return_pair=False):
    pair,motion=static_pair(frames)
    q=np.asarray(depths)
    if q.shape!=(8,*frames[0][0].shape):
        raise ValueError("depth_shape")
    valid=(q!=65535)&(q>0)
    # Valid median with >=6 votes. Do not fill holes from older measurements.
    votes=valid.sum(axis=0)
    z=np.sort(np.where(valid,q,65535),axis=0)
    med=np.take_along_axis(z,(votes//2)[None],axis=0)[0]
    agree=valid & (np.abs(q.astype('i')-med.astype('i'))<=16)
    fused=np.where((agree.sum(axis=0)>=6)&agree[-1],med,65535).astype('<u2')
    return (pair,motion,fused) if return_pair else fused


def measurement_gate(result,shape):
    if not result.get("valid"):
        return result
    if min(shape)<480:
        return dict(valid=False,reject_reason="thumbnail_diagnostic_only")
    if not result.get("fit",{}).get("accepted",False):
        return dict(valid=False,reject_reason="no_independent_fit")
    fit=result["fit"]
    if abs(result["plane_n"][2])>=.72 and fit.get("change_fraction",0)>.015:
        # Independent image evidence is needed before a large displacement
        # of the established contour is allowed into the live display.
        return dict(valid=False,reject_reason="contour_disagreement")
    return result
