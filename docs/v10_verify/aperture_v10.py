"""Offline cost experiment with the existing 5-path, strict, Q6 and ZNCC chain.

The 7x7 valid predicate is unchanged. Kernels below use only samples from that
aperture, even at its boundaries. Invalid candidates still have cost 63.
"""
from train_io import ROOT,Path,np,cv2,sha,require
import stereo_v6_golden as prod
from numba import njit

MODES=("production","binomial","hybrid","symmetric")

@njit(cache=True)
def describe(img,method):
    h,w=img.shape
    code=np.zeros((h,w),np.uint64)
    tile=np.zeros((7,7),np.int32)
    temp=np.zeros((7,7),np.int32)
    for y in range(h):
        for x in range(w):
            for j in range(7):
                for i in range(7):
                    v,u=y+j-3,x+i-3
                    tile[j,i]=np.int32(img[v,u]) if 0<=u<w and 0<=v<h else 0
            center=(4*tile[3,3]+tile[3,2]+tile[3,4]+tile[2,3]+tile[4,3]+4)>>3
            for j in range(7):
                for i in range(7):
                    temp[j,i]=tile[j,max(0,i-1)]+2*tile[j,i]+tile[j,min(6,i+1)]
            soft=temp[2,3]+2*temp[3,3]+temp[4,3]
            bits=np.uint64(0)
            for j in range(7):
                for i in range(7):
                    a=7*j+i
                    if a==24:continue
                    bit=a if a<24 else a-1
                    if method==0 or (method==2 and abs(j-3)<3 and abs(i-3)<3):
                        flag=tile[j,i]<center
                    else:
                        v=temp[max(0,j-1),i]+2*temp[j,i]+temp[min(6,j+1),i]
                        if method==3:
                            py=6-j
                            px=6-i
                            ref=temp[max(0,py-1),px]+2*temp[py,px]+temp[min(6,py+1),px]
                            flag=v+32<ref
                        else:flag=v<soft
                    if flag:bits|=np.uint64(1)<<np.uint64(bit)
            code[y,x]=bits
    return code

def codes(a,valid,method):
    if method==0:return prod._census7_and_mask(a,valid,True)
    out=describe(a,method)
    ok=cv2.erode(valid,np.ones((7,7),np.uint8),borderType=cv2.BORDER_CONSTANT,borderValue=1)
    return out,ok

def camera(l,r,mode,vl=None,vr=None):
    i=MODES.index(mode)
    need=lambda a:a.dtype==np.uint8 and a.shape==l.shape and a.flags.c_contiguous
    if vl is None:vl=np.ones_like(l)
    if vr is None:vr=np.ones_like(r)
    require(l.ndim==2 and all(map(need,(l,r,vl,vr))),"input planes")
    cl,wl=codes(l,vl,i)
    cr,wr=codes(r,vr,i)
    cost=prod._cost_u6_v6(l,r,cl,cr,wl,wr,96,True)
    s=prod._v5._sgm_paths_numba(l,cost,5)
    raw,lr,uq=prod._wta_lrc_v6(s,cost,6,4,1,True)
    del cost,s
    med,cf=prod._median5_v6(raw,lr,uq)
    q,c,_,_=prod._zncc11_v6(l,r,vl,vr,med,cf,96,prod.LOG2_Q16_ROM,True)
    return q,c

def scalar(img,x,y,mode):
    h,w=img.shape
    pad=np.pad(img.astype("i"),3)[y:y+7,x:x+7]
    p=np.pad(pad,1,mode="edge")
    K=np.outer([1,2,1],[1,2,1])
    a=np.array([[(K*p[i:i+3,j:j+3]).sum() for j in range(7)] for i in range(7)])
    raw=pad<((int(pad[3,3])*4+int(pad[2,3])+int(pad[4,3])+int(pad[3,2])+int(pad[3,4])+4)//8)
    out=a<a[3,3]
    if mode=="production":out=raw
    if mode=="hybrid":out[1:-1,1:-1]=raw[1:-1,1:-1]
    if mode=="symmetric":out=a+32<a[::-1,::-1]
    return sum(1<<j for j,x in enumerate(np.delete(out,24)) if x)

def check():
    rng=np.random.default_rng(441)
    n=0
    for k in range(4):
        im=rng.integers(0,256,size=(23,29),dtype="u1")
        if k==1:im.fill(0)
        if k==2:im.fill(255)
        v=(rng.random(im.shape)>.018).astype("u1")
        prev,ok=prod._census7_and_mask(im,v,True)
        require(np.array_equal(prev,describe(im,0)),"reference bit order")
        for i,name in enumerate(MODES):
            got,mask=codes(im,v,i)
            require(np.array_equal(mask,ok),"mask changed")
            for y,x in np.ndindex(im.shape):
                require(int(got[y,x])==scalar(im,x,y,name),"descriptor")
                n+=1
    base=prod.run_stereo_v6(im,im,ok_l=v,ok_r=v)
    q,c=camera(im,im,MODES[0],v,v)
    require(np.array_equal(q,base["ref_q"]) and np.array_equal(c,base["ref_conf"]),"golden chain")
    return n

if __name__=="__main__":print("PASS descriptors",check())

