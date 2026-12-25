"""11x11 triple ZNCC integer model, normalized log2 via 256 segments + interpolation."""
from extras import ncc
from planes import fit
from sweep import *
lut=np.rint(65536*np.log2(1+np.arange(257)/256)).astype('int64')
@njit
def lg(x):
    e=0
    tmp=x
    while tmp>1:
        tmp>>=1
        e+=1
    frac=((x<<16)>>e)-65536
    j=frac>>8
    return (e<<16)+lut[j]+(((lut[j+1]-lut[j])*(frac&255)+128)>>8)
@njit
def corr(q,l,r,threshold,floor):
    H,W=l.shape
    out=q.copy()
    t=np.zeros(3,np.int64)
    for y in range(5,H-5):
        for x in range(6,W-6):
            d=(np.int32(q[y,x])+32)//64
            if d<=0 or x-d<=5:continue
            for k in range(3):
                a,b,c,u,v=0,0,0,0,0
                for i in range(y-5,y+6):
                    for j in range(x-5,x+6):
                        L=np.int64(l[i,j])
                        B=np.int64(r[i,j-d-k+1])
                        a+=L
                        b+=B
                        u+=L*L
                        v+=B*B
                        c+=L*B
                cov=121*c-a*b
                m=121*u-a*a
                n=121*v-b*b
                t[k]=max(floor,2*lg(cov)-lg(m)-lg(n)) if min(m,n,cov)>0 else floor
            if t[1]<threshold or t[1]<max(t[0],t[2]):continue
            den=2*t[1]-t[0]-t[2]
            if den>1891:
                out[y,x]=64*d+(64*(t[2]-t[0])+den)//(2*den)
    return out

def fix(q,l,r):
    return corr(q,l,r,round(131072*np.log2(.65)),round(131072*np.log2(.05)))
if __name__=='__main__':
    print('tag,z,mae,change_pct,max_codes,L,W,H,V,pass',flush=True)
    print(lut[256],round(131072*np.log2(.65)),round(131072*np.log2(.05)),file=sys.stderr)
    for z,lim in [(500,1),(1000,1.5),(2000,2),(3000,3)]:
        l,r,gt,*_=render(z,1280)
        q=np.load(OUT/f'm1280_{z}_6.npy')
        ref=np.load(OUT/f'ncc11log_{z}.npy')
        v=fix(q,l,r)
        np.save(OUT/f'fixed{z}.npy',v)
        baseline=fit(l,r,q)
        result=fit(l,r,v)
        for tag,a,pred in [('geometryOnly',q,baseline),('fixed',v,result)]:
            diff=abs(a.astype(int)-ref)
            ok=a!=65535
            err=abs(pred/np.r_[180,120,80,180*120*80]-1)*100
            mae=np.abs(a[ok]/64-gt[ok]).mean()
            print(tag,z,round(mae,6),round(100*np.mean(diff!=0),5),diff.max(),*np.round(err,4),int(np.all(err<lim)),sep=',',flush=True)

