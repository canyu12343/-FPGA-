"""Spatial support alternatives for an optical demonstration, never a safety controller.

The minimum depth sample in the OSC9 certificate remains independent from
alarm level. A bearing is not a free-space certificate for unsensed regions.
"""
import numpy as np
from udp_contest_v9 import reliable
from .panels import need

METHODS=("osc9","correlated","peak","one_tile","two_tiles","joint_tile","aperture")
SHAPE=(480,640)


def thresholds(cam):
    fb=int(round(cam["fx"]*cam["baseline_mm"]*64))
    need(fb>0 and cam["d_cx"]==0.,"expected rectified zero principal point offset")
    return (fb+1199)//1200,(fb+599)//600


def sectors(a):
    return a.reshape(480,5,128).sum(axis=(0,2),dtype=np.int32)


def octets(a):
    # Reduce the continuous image in disjoint 8x8 support cells.
    return a.reshape(60,8,5,16,8).sum(axis=(1,4),dtype=np.int32)


def decision(bits,valid):
    worst=max(bits)
    if valid<4096 and worst!=2:worst=3
    return dict(severity=int(worst),sectors=list(map(int,bits)))


def masks(q,c):
    ok=reliable(q,c)
    return ok,ok&((c&64)!=0),ok&((c&128)!=0)


def compare(q,c,cam):
    need(q.shape==SHAPE and c.shape==q.shape and q.dtype==np.uint16 and c.dtype==np.uint8,"bad sensor")
    valid,correlated,peak=masks(q,c)
    strength=sectors(correlated)
    levels=np.zeros((len(METHODS),5),int)
    counts={}
    for severity,limit in enumerate(thresholds(cam),1):
        a,b,d=(v&(q>=limit) for v in (valid,correlated,peak))
        n=sectors(a)
        k=sectors(b)
        t=sectors(d)
        primary=octets(a)
        rating=octets(b)
        strong=octets(d)
        # Count distinct tiles. An 8x8 square covers 1/16 of a sector's width.
        sumtiles=lambda arr:arr.sum(axis=(0,2))
        dense=sumtiles(rating>=24)
        diverse=sumtiles(strong>=8)
        joint=sumtiles((primary>=24)&(rating>=8))
        candidates=[n>=24,k>=24,t>=24,dense>=1,(diverse>=2)&(t>=24),
                    (joint>=1)&(k>=24),(dense>=1)|(diverse>=3)]
        levels[np.stack(candidates)]=severity
        counts[str(severity)]=dict(native=n.tolist(),correlated=k.tolist(),peak=t.tolist(),
           dense=dense.tolist(),diverse=diverse.tolist(),joint=joint.tolist())
    sizes=[int(a.sum()) for a in (valid,correlated,peak)]
    results={method:decision(row,sizes[0 if i==0 else 2 if i==2 else 1])
                     for i,(method,row) in enumerate(zip(METHODS,levels,strict=True))}
    return dict(evidence=counts,levels=results,pixels=sizes,coverage=strength.tolist())
