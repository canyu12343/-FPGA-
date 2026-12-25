"""Reproducible confidence subsets. No filtering, scaling or replacing measured depths."""
import cv2
import numpy as np
from udp_contest_v9 import reliable
from . import measure as m,table_native
from .panels import need

METHODS=("native","quality","nearby")


def selectors(q,c):
    need(q.ndim==2 and q.shape==c.shape and q.dtype==np.uint16 and c.dtype==np.uint8,"bad Q6")
    good=reliable(q,c)
    checked=good&((c&64)!=0)
    # A weaker original observation can rely on measured support only
    # inside the same aperture and within one disparity pixel of its own code.
    # The sum is a test, never used as returned disparity.
    def total(a):
        return cv2.boxFilter(a,cv2.CV_32S,(7,7),normalize=False,borderType=cv2.BORDER_CONSTANT)
    n=total(checked.astype("u1"))
    s=total(np.where(checked,q,np.uint16(0)))
    neighbour=(n>=8)&(abs(n*q.astype("i")-s)<=n*64)
    return dict(native=good,quality=checked,nearby=checked|(neighbour&good))


def select(data,choice):
    l,r,q,c=data
    if choice=="native":return data
    keep=selectors(q,c)[choice]
    return (l,r,np.where(keep,q,np.uint16(65535)),np.where(keep,c,np.uint8(0)))


def trial(data,cam,choice):
    need(choice in METHODS,"unsupported filter")
    current=select(data,choice)
    try:
        v=m.rigid(current,cam)
        if v.get("box"):
            v["depth_proof"]=table_native.witness(v["box"],data,cam)
    except m.NUMERIC as e:v=dict(reason=str(e)[:80])
    return dict(v,pixels=int(reliable(*current[2:]).sum()))
