"""Single-exposure alternatives for the hardware locator, independent of measurement.

The centre must be a valid, measured Q6. A spatial decision may bridge
weak row statistics, never replace a missing measurement. All arithmetic
is integer. The full depth map and the obstacle path remain unchanged.
"""
from .row_modes import signal,rr
from udp_contest_v9 import reliable
import numpy as np
import cv2


def rails(q,c,left):
    # Keep the 16 existing parallel order-statistic slots in each bank.
    y,x=np.ogrid[:480,:640]
    d=q.astype('i')
    valid=reliable(q,c)&(d>=64)&(d<=6080)
    anchors=(left,640-left)
    def estimate(k):
        pos=np.arange(k-30,k+31,4)
        values=valid[:,pos]
        n=values.sum(1)
        bank=np.sort(np.where(values,d[:,pos],8191),axis=1)
        j=np.arange(480)
        return n>=6,bank[j,n//2],bank[j,(3*n-1)//4]-bank[j,n//4]
    a,l,s=estimate(anchors[0])
    b,r,t=estimate(anchors[1])
    w=np.maximum(s,t)
    span=640-2*left
    ok=a&b&(w<=48)&(abs(l-r)<=span)
    active=valid&(x<632)&(y>=8)&(y<472)&(64*(x-8)>=d)
    return active,l,r,w,ok


def filter_rows(l,r,w,ok):
    # At most two missing or contaminated rows within a five-row window.
    # Independent component medians are robust to large horizontal streaks.
    n=np.convolve(ok.astype('i'),np.ones(5,'i'),mode='same')
    def middle(x):
        y=np.pad(np.where(ok,x,8191),2,constant_values=8191)
        a=np.lib.stride_tricks.sliding_window_view(y,5)
        return np.sort(a,axis=1)[np.arange(len(x)),n//2]
    return middle(l),middle(r),middle(w),n>=3


def votes(values,k):
    return cv2.boxFilter(values.astype('i2'),-1,(k,k),normalize=False,borderType=cv2.BORDER_CONSTANT)


def methods(q,c,left=128):
    active,l,r,w,ok=rails(q,c,left)
    span=640-2*left
    choose=left==128
    x=np.arange(640,dtype='i')-left
    for name,stats in (("line",(l,r,w,ok)),("plane",filter_rows(l,r,w,ok))):
        lo,hi,width,valid=[s[:,None] for s in stats]
        delta=(q.astype('i')-lo)*span-(hi-lo)*x
        margin=span*np.maximum(width,4)
        supported=valid&active
        hit=supported&(delta>=margin)
        if choose and name=="line":
            # Compare to the original signal function before releasing a run.
            a,b,s,enable,_,_=signal(q,c)
            if not (np.array_equal(a,active) and np.array_equal(b,delta) and
                    np.array_equal(s,width) and np.array_equal(enable,valid)):
                raise AssertionError("legacy arithmetic")
            yield "e93",np.where(valid,rr(hit),active&(c>=128))
            yield "strict",rr(hit)
        # Three methods for a square support window, one decision per centre.
        # 1. Positive residual in an absolute majority of the spatial window.
        # 2. Strong evidence gets a second vote, negative evidence vetoes.
        # 3. Compare positive against negative as an occupancy-independent sign statistic.
        suffix=str(left)+"_"+name
        k=7
        positive=supported&(delta*2>=margin)
        negative=supported&(2*delta<=-margin)
        yield "major_"+suffix,active&(votes(hit,k)>k*k//2)
        unit=hit.astype('i2')+(supported&(delta>=2*margin))-negative
        yield "mass_"+suffix,active&(votes(unit,k)>=k*k//2+1)
        signed=positive.astype('i2')-negative
        yield "sign_"+suffix,active&(votes(signed,k)>k*k//2)


def rank(mask,left,original=False):
    n,ids,s,xy=cv2.connectedComponentsWithStatsWithAlgorithm(
        mask.astype('u1'),4,cv2.CV_32S,cv2.CCL_WU)
    x,y,w,h,a=s.T
    keep=(x>left+30)&(x+w<=640-left-30)&(y>8)&(y+h<=471)&(w>=7)&(h>=7)&(a>=(484 if original else 121))
    keep[0]=False
    def pick(sel):
        ix=np.flatnonzero(sel)
        res=[]
        for k in ix[np.argsort(-a[ix],kind="stable")[:4]]:
            l,t,ww,hh,area=map(int,s[k])
            res.append([l,t,l+ww-1,t+hh-1,area])
        return res
    yield "",pick(keep)
    # Density and aspect guard. It never changes the coordinates of a component.
    if not original:yield "_dense",pick(keep&(a*3>=w*h)&(w*6>=h)&(h*6>=w))


def variants(q,c):
    for left in (128,96):
        for name,mask in methods(q,c,left):
            for key,items in rank(mask,left,name=="e93"):
                yield name+key,items
