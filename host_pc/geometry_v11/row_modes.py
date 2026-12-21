"""Alternative frame-local FPGA gates. No temporal fill and no target metadata."""
import cv2
import numpy as np
from udp_contest_v9 import reliable


def signal(q,c):
    y,x=np.ogrid[:480,:640]
    d=q.astype(np.int32)
    v=reliable(q,c)&(d>=64)&(d<=6080)
    def rail(k):
        col=np.arange(k-30,k+31,4)
        use=v[:,col]
        n=use.sum(1)
        data=np.sort(np.where(use,d[:,col],8191),axis=1)
        j=np.arange(480)
        return (n>=6)[:,None],data[j,n//2,None],(data[j,(3*n-1)//4]-data[j,n//4])[:,None]
    a,l,u=rail(128)
    b,r,w=rail(512)
    sigma=np.maximum(u,w)
    supported=a&b&(sigma<=48)&(abs(l-r)<=384)
    active=v&(x<632)&(y>=8)&(y<472)&(64*(x-8)>=d)
    residue=d*384-l*(512-x.astype("i"))-r*(x.astype("i")-128)
    return active,residue,sigma,supported,l,r


def rr(seed):
    pair=seed[:,1:]&seed[:,:-1]
    return np.pad(pair,((0,0),(1,0)))|np.pad(pair,((0,0),(0,1)))


def choose(q,c):
    active,rho,w,ok,l,r=signal(q,c)
    strict=np.maximum(2*w+8,np.where(l+r>=1600,32,16))
    iqr=np.maximum(w,4)
    order=np.maximum((w+1)//2,4)
    m=int(ok.sum())
    z=active&(c>=128)
    for key,margin in (("legacy",strict),("iqr",iqr),("order",order)):
        hit=active&ok&(rho>=384*margin)
        yield key,rr(hit)
        if key=="legacy":continue
        def near(a,k):
            return cv2.boxFilter(a.astype("u1"),-1,(k,k),normalize=False,borderType=cv2.BORDER_CONSTANT)
        yield key+"_vote3",active&(near(hit,3)>=5)
        yield key+"_vote5",active&(near(hit,5)>=13)
        yield key+"_switch",np.where(ok,rr(hit),z)
        yield key+"_global",rr(hit) if m>=80 else z


def boxes(v):
    n,index,s,_=cv2.connectedComponentsWithStatsWithAlgorithm(
        v.astype("u1"),4,cv2.CV_32S,cv2.CCL_WU)
    x,y,w,h,a=s.T
    basic=(x>8)&(x+w<=631)&(y>8)&(y+h<=471)&(w>=7)&(h>=7)&(a>=121)
    basic[0]=False
    stripe=basic&(x>158)&(x+w<=482)
    keep=basic&(a*3>=w*h)
    for name,sel in (("cell",stripe),("solid",keep)):
        ix=np.flatnonzero(sel)
        ids=ix[np.argsort(-a[ix],kind="stable")[:4]]
        found=[]
        for k in ids:
            u,y1,ww,hh,l=map(int,s[k])
            found.append([u,y1,u+ww-1,y1+hh-1,l])
        yield name,found


def run(q,c):
    return {k+"_"+suffix:v for k,x in choose(q,c) for suffix,v in boxes(x)}
