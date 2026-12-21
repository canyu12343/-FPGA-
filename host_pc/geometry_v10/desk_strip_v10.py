"""Independent integer oracle for the side-strip VGA CCL input only."""
import numpy as np

def foreground(q,conf):
    if q.shape!=(480,640) or q.dtype!=np.uint16 or conf.shape!=q.shape or conf.dtype!=np.uint8:
        raise ValueError("calibrated VGA Q6 expected")
    z=q.astype(np.int32)
    valid=(z>=64)&(z<=6080)&((conf&0x12)==2)
    def summary(x):
        cols=np.arange(x-30,x+31,4)
        good=valid[:,cols]
        n=good.sum(1)
        data=np.sort(np.where(good,z[:,cols],8191),axis=1)
        i=np.arange(480)
        center=data[i,n//2]
        spread=data[i,(3*n-1)//4]-data[i,n//4]
        return center[:,None],spread[:,None],(n>=6)[:,None]
    a,u,ok1=summary(128)
    b,v,ok2=summary(512)
    width=np.maximum(u,v)
    ok=ok1 & ok2 & (width<=48) & (abs(a-b)<=384)
    gap=np.maximum(2*width+8,np.where(a+b>=1600,32,16))
    y,x=np.ogrid[:480,:640]
    eligible=valid & ok & (x<632) & (y>=8) & (y<472) & (64*(x-8)>=z)
    hits=eligible&((z-a-gap)*384 >= (x-128)*(b-a))
    linked=hits[:,1:]&hits[:,:-1]
    fg=np.zeros_like(hits)
    fg[:,1:]|=linked
    fg[:,:-1]|=linked
    return fg,int(ok.sum())
