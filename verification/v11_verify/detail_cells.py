"""Display-only PG200 depth cells. No input is returned to metrology."""
import numpy as np
from panel_wire_scan import reduce_pixels
from panel_art import HEAT
from dev_pixels import require

# Quarter pixel through the long-range branch, then one and two pixels.
LOW=np.r_[np.arange(0,1024,16),np.arange(1024,3072,64),np.arange(3072,6144,128)]
OLD=np.r_[np.arange(0,1024,64),np.arange(1024,3072,256),np.arange(3072,6144,512)]
MASK=(1<<np.arange(4)).astype(np.uint16)


def blocks(a):
    h,w=a.shape
    return a.reshape(h//2,2,w//2,2).transpose(0,2,1,3).reshape(h//2,w//2,4)


def image(v):
    h,w,n=v.shape
    assert n==4
    return v.reshape(h,w,2,2).transpose(0,2,1,3).reshape(2*h,2*w)


def native(frame):
    q,c=frame["disp_q"],frame["conf"]
    return (q>0)&(q<6144)&((c&0x52)==0x42)


def cells(frame,limit=32,minimum=2):
    # The second of four ordered values is a genuine observation whenever
    # two positions qualify. Unknowns are sorted behind all real values.
    z=blocks(np.where(native(frame),frame["disp_q"],8191)).astype(np.int32)
    a,m,b,d=np.moveaxis(np.sort(z,axis=2),2,0)
    close=(z<6144)&(np.abs(z-m[...,None])<=limit)
    # Do not choose between two well-supported layers at a discontinuity.
    split=(d<6144)&(m-a<=limit)&(b-m>limit)&(d-b<=limit)
    near=close&((close[..., [1,0,3,2]])|(close[..., [2,3,0,1]]))
    keep=(near.sum(2)>=minimum)&~split
    mask=np.where(keep,(near*MASK).sum(2),0)
    code=np.where(keep,np.searchsorted(LOW,m,side="right"),0)
    light=(blocks(frame["left"]).sum(2,dtype=np.int32)*15+512)//1024
    return (code*256+mask*16+light).astype("<u2")


def layers(packed,legacy=False):
    table=OLD if legacy else LOW
    k=packed.astype(np.int32)>>(4 if legacy else 8)
    require(k.min()>=0 and k.max()<=len(table),"illegal depth bin")
    mid=np.r_[0,(np.r_[table[1:],6144]+table)/2]
    if legacy:
        enabled=np.broadcast_to((k>0)[...,None],(*k.shape,4))
    else:
        enabled=((packed[...,None]>>4)&MASK)>0
        require(np.all((k>0)==enabled.any(2)),"invalid visibility")
    return image(enabled),image(np.where(enabled,mid[k][...,None],0))


def palette():
    # Use a fixed colour scale in every frame. Interpolate the original
    # PG200 stops at the physical centres of the new display bins.
    centers=(np.r_[LOW[1:],6144]+LOW)/2
    prev=(np.r_[OLD[1:],6144]+OLD)/2
    out=np.zeros(len(LOW),np.uint32)
    for shift in (16,8,0):
        base=(np.array(HEAT[1:])>>shift)&255
        rgb=np.rint(np.interp(centers,prev,base)).astype(np.uint32)
        out|=rgb<<shift
    return np.r_[np.uint32(HEAT[0]),out]
