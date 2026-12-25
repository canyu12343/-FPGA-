"""Motion checks and alternatives for an explicitly stationary 8-frame shot.

Never touches the live depth cloud. Even when temporal selection is requested,
every retained disparity is a hardware sample also supported in the last frame.
"""
import cv2
import numpy as np
from udp_contest_v9 import reliable
from . import measure as m, fixed_session as fs
from .panels import need


def change(a,b):
    """Look for signed, spatially coherent change in either eye.

    A small parcel can occupy far less than 1% of a VGA frame. Averaging
    over the frame hides an entire disappearance. Use overlapping six-pixel
    squares at two-pixel pitch. Normalize by the robust spread *after* the
    filter, since the sensor and rectification correlate adjacent samples.
    """
    need(a.shape==b.shape and a.dtype==b.dtype==np.uint8 and a.ndim==2,"unexpected_eye")
    delta=cv2.subtract(a,b,dtype=cv2.CV_16S)
    avg=cv2.boxFilter(delta,cv2.CV_32F,(6,6),normalize=True)[3:-2:2,3:-2:2]
    need(avg.size>=256,"insufficient_image")
    sampled=avg[::3,::3]
    center=float(np.median(sampled))
    sigma=1.4826*float(np.median(abs(sampled-center)))
    peak=max(float(avg.max())-center,center-float(avg.min()))
    # Use a floor of one digital level on local noise. Retain a separate
    # common-mode limit so a uniform exposure step cannot prove stability.
    return max(abs(center)/4.,peak/(9.*max(1.,sigma)))


def check(images):
    need(len(images)==8,"eight_native_frames_required")
    # Compare to the actual endpoint, including the two interior transitions
    # when the target is briefly removed and put back.
    scores=[change(u,v) for pair in images[:-1] for u,v in zip(pair,images[-1],strict=True)]
    return max(scores)


def guard(frames,geom):
    imgs=fs.observe(frames,geom)
    score=check(imgs)
    need(score<=1.,"moved_surface")
    return imgs,score


def observed(frames,images,*,light,depth):
    """Two independent switches. No stereo correspondence is computed here."""
    anchor=frames[-1]
    left,right,q,c=m.planes(anchor)
    if light:
        left,right=np.rint(images.mean(0,dtype="f")).astype("u1")
    if depth:
        invalid=np.uint16(65535)
        stack=np.stack([np.where(reliable(f["disp_q"],f["conf"]),f["disp_q"],invalid)
                        for f in frames])
        n=(stack!=invalid).sum(0,dtype=np.uint8)
        order=np.sort(stack,axis=0)
        median=np.take_along_axis(order,(n//2)[None],axis=0)[0]
        # Same 1/4 pixel agreement and six native votes as temporal_v7.
        agree=(stack!=invalid)&(abs(stack.astype("i")-median.astype("i"))<=16)
        use=(agree.sum(0)>=6)&agree[-1]
        q=np.where(use,median,invalid)
        c=np.where(use,c,np.uint8(0))
        need(not np.any(use&~(stack==q).any(0)),"non_hardware_code")
        need(not np.any(use&~reliable(anchor["disp_q"],anchor["conf"])),"missing_current_support")
    data=(left,right,q,c)
    for plane in data:plane.flags.writeable=False
    return data


def last_supported(box,anchor,cam):
    return fs.depth_proof(box,m.planes(anchor),cam)
