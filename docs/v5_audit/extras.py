from sweep import *
@njit
def cross(q,l):
    out=q.copy()
    for y in range(1,l.shape[0]-1):
        for x in range(1,l.shape[1]-1):
            m=np.int32(q[y,x])
            if m==65535: continue
            a=0
            b=0
            for i in range(y-1,y+2):
                for j in range(x-1,x+2):
                    d=np.int32(q[i,j])
                    t=abs(np.int32(l[i,j])-np.int32(l[y,x]))
                    if d!=65535 and abs(d-m)<=16 and t<24:
                        w=(2 if t<8 else 1)*(2 if i==y else 1)*(2 if j==x else 1)
                        a+=d*w
                        b+=w
            out[y,x]=(a+b//2)//b
    return out
@njit
def ncc(q,l,r,R,kind):
    H,W=l.shape
    out=q.copy()
    t=np.zeros(3)
    N=(2*R+1)**2
    for y in range(R,H-R):
        for x in range(R+1,W-R-1):
            d=(np.int32(q[y,x])+32)//64
            if d<=0 or x-d<=R:continue
            for k in range(3):
                a,b,c,u,v=0.,0.,0.,0.,0.
                for i in range(y-R,y+R+1):
                    for j in range(x-R,x+R+1):
                        L=np.float64(l[i,j])
                        B=np.float64(r[i,j-d-k+1])
                        a+=L
                        b+=B
                        u+=L*L
                        v+=B*B
                        c+=L*B
                t[k]=(N*c-a*b)/np.sqrt(max(1.,(N*u-a*a)*(N*v-b*b)))
            if t[1]<0.65 or t[1]<max(t[0],t[2]):continue
            if kind:
                for k in range(3):t[k]=np.log(max(.05,t[k]))
            den=2*t[1]-t[0]-t[2]
            if den>.01:
                out[y,x]=int(64*d+32*(t[2]-t[0])/den+.5)
    return out

def burst(z,w=1280,n=16):
    q0=np.load(OUT/f'm{w}_{z}_6.npy')
    s=np.zeros_like(q0,np.uint32)
    count=np.zeros_like(q0,np.uint8)
    for i in range(n):
        l,r,gt,*_=render(z,w,idx=i)
        if not i:l0=l
        q=q0 if not i else trim(refine(predict(l,r),6))
        use=(q0!=65535)&(q!=65535)&(np.abs(l.astype(int)-l0)<=8)&(np.abs(q.astype(int)-q0)<=24)
        count+=use
        s+=np.where(use,q,0).astype(np.uint32)
        if i+1 in [4,16]:
            out=np.where(count>0,(s+count//2)//np.maximum(count,1),65535).astype(np.uint16)
            score('burst'+str(i+1),z,l0,gt,out,6)
            np.save(OUT/f'b{i+1}_{z}.npy',out)
if __name__=='__main__':
    print('tag,z,mae,coverage,bad1,L,W,H,V,pass',flush=True)
    for z in [3000,2000,1000,500]:
        if sys.argv[1]=='temporal':
            burst(z)
        else:
            l,r,gt,*_=render(z,1280)
            q=np.load(OUT/f'm1280_{z}_6.npy')
            score('cross',z,l,gt,cross(q,l),6)
            for rad,kind in [(3,0),(3,1),(5,1)]:
                tag='ncc'+str(2*rad+1)+('log' if kind else 'par')
                fine=ncc(q,l,r,rad,kind)
                score(tag,z,l,gt,fine,6)
                np.save(OUT/f'{tag}_{z}.npy',fine)

