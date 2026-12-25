"""Same-exposure support masks for PG200 Q6. Never write a disparity or fill a gap.

All comparisons use unsigned original Q6 values, not interpolated intensity.
A test may screen a centre measurement against a neighbourhood. It must never
admit a code that failed the original validity / filled-point tests.
"""
import numpy as np
from udp_contest_v9 import reliable

METHODS=("raw","zncc","peak","symmetric","two_axes","two_rings","open","strict",
         "causal","plane","tail","majority","backward","split","verified","compact")
SHAPE=(480,640)


def evaluate(q,c):
    if q.shape!=SHAPE or c.shape!=q.shape or q.dtype!=np.uint16 or c.dtype!=np.uint8:
        raise ValueError("expected VGA Q6 and confidence byte")
    valid=reliable(q,c)
    test=valid&((c&64)!=0)
    peak=test&((c&128)!=0)
    # An invalid neighbour can never be close to a valid code in [1,6143].
    d=np.where(valid,q,0).astype("i2")
    a=np.pad(np.where(test,d,-8192),8,constant_values=-8192)

    def tap(x,y):
        return a[8+y:488+y,8+x:648+x]

    def yes(x,y,r=64):
        return (abs(tap(x,y)-d)<=r).astype("u1")

    def support(r):
        return sum(yes(x*r,y*r) for x,y in
            ((-1,0),(1,0),(-1,-1),(0,-1),(1,-1),(-1,1),(0,1),(1,1)))

    def history(r):
        near=tuple(yes(x*r,-r) for x in (-1,0,1))
        far=tuple(yes(x*r,-2*r) for x in (-1,0,1))
        side=yes(-r,0)+yes(r,0)
        return side,sum(near),sum(far)

    x=np.arange(640)[None,:]
    inner=support(2)
    outer=support(4)
    close,total=0,0
    # Approximate linear disparity along a line. Bound each arm separately
    # so that two unrelated depths cannot validate an occluded centre.
    for u,v in ((4,0),(0,4),(4,4),(4,-4)):
        l=tap(-u,-v)-d
        r=tap(u,v)-d
        in_range=(abs(l)<=128)&(abs(r)<=128)
        close=close+((abs(l+r)<=32)&in_range).astype("u1")
        total=total+in_range.astype("u1")

    side,near,far=history(4)
    body=side+near+far
    tail=sum(yes(i,j) for i,j in
        ((-4,0),(-8,0),(-4,-4),(0,-4),(4,-4),(-4,-8),(0,-8),(4,-8)))
    small=sum(history(2))
    higher=(body>=4)&(side>=1)&(near>=1)
    lower=(body>=2)&(side>=1)&(near+far>=1)
    modes=(valid,test,peak,test&(outer>=4),test&(close>=2),
           test&(inner>=4)&(outer>=3),
           (test&(outer>=2))|(valid&(outer>=5)),
           (test&(inner>=4)&(outer>=4)&(close>=1)),
           test&higher,test&(total>=2)&(close>=1),
           test&(tail>=4),test&(body>=4),
           (test&(body>=2))|(valid&(body>=5)),
           (test&higher)|(peak&lower),
           (test&higher)|(valid&(body>=6)&(side==2)),
           test&(small>=4)&(x<638))
    result=np.zeros(SHAPE,"u2")
    for i,(_,mask) in enumerate(zip(METHODS,modes,strict=True)):
        result|=mask.astype("u2")<<i
    return result
