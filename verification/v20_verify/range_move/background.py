"""Offline drift check on independently validated stationary Q6 tracks.

No image synthesis, range labels or access to simulation truth here. This is
not the tracker. Its caller must establish optical correspondence first.
"""
from dataclasses import dataclass
import numpy as np

from fit import require,metric


def centered(background):
    """Robust two-way additive model where one row is one exposure.

    Each column is anchored to a different tile of a stationary backdrop.
    There is no oracle depth. DC cannot be observed, so leave it in b.
    """
    require(background.ndim==3 and background.shape[:2]==(3,8)
            and background.dtype.kind in "ui" and background.size>0
            and np.min(background)>=0 and np.max(background)<96*64,'invalid_reference')
    rows = background.reshape(24,-1)/64.
    good = rows>0.
    # Both halves of every stop must observe each retained cell more than once.
    mask = np.min(good.reshape(6,4,-1).sum(axis=1),axis=0)>=2
    good = good[:,mask]
    require(np.min(good.sum(axis=1))>=32,'missing_reference')
    q = rows[:,mask]
    base = np.nanmedian(np.where(good,q,np.nan),axis=0)
    delta = np.zeros((24,1))
    for _ in range(6):
        residual = q-base-delta
        w = good/(1.+(residual/.30)**2)
        base = (w*(q-delta)).sum(axis=0)/w.sum(axis=0)
        delta = (w*(q-base)).sum(axis=1,keepdims=True)/w.sum(axis=1,keepdims=True)
        delta -= delta.mean()
    return delta.reshape(3,8)


@dataclass(frozen=True)
class Decision:
    free: object
    guarded: object
    selected: bool
    uncertainty: float
    disagreement: float


def correct(shape,ratio,allowed,data,bg):
    # Alternate independent cells. An observed shift is meaningful only for
    # the stationary region; agreement cannot catch a bias specific to the lid.
    a,b = (centered(bg[:,:,k::2]) for k in range(2))
    disagreement = np.sqrt(np.mean((a-b)**2))
    require(disagreement < .1,'reference_conflict')
    bias=.5*(a+b)
    args=(shape,ratio,allowed,data.raw,data.focal,data.baseline)
    free=metric(*args,offset=True,frame_bias=bias)
    # Delete the i-th exposure of all three stops at once. Avoid promoting
    # repeated neighbours or blocks to independently measured viewpoints.
    leave=np.array([metric(*args,offset=True,frame_bias=bias,omit=i).bias_px for i in range(8)])
    uncertainty=float(np.sqrt(7.*np.var(leave)))
    selected=bool(abs(free.bias_px)>max(2./64.,3.*uncertainty))
    guarded=free if selected else metric(*args,offset=False,frame_bias=bias)
    return Decision(free,guarded,selected,uncertainty,float(disagreement))
