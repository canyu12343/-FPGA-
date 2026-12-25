"""Independent scalar (including signed bounds) vs local display veto."""
from train_io import np
from geometry_v10 import q6_witness as w

def reference(L,R,q,c):
    b=np.zeros_like(c)
    size_y,size_x=q.shape
    def trust(y,x):
        return 1<=int(q[y,x])<=6143 and bool(c[y,x]&2) and not bool(c[y,x]&16)
    def corr(v,u,s,t):
        from math import sqrt
        a=sum(v)/9
        d=sum(u)/9
        vs=[z-a for z in v]
        us=[z-d for z in u]
        m=sum(z*z for z in vs)
        n=sum(z*z for z in us)
        if min(m,n)+1.e-8<9*s*s:return False
        return sum(z*p for z,p in zip(vs,us))+1.e-8>=t*sqrt(m*n)
    for y in range(2,size_y-2):
        for x in range(2,size_x-2):
            if not trust(y,x):continue
            u=x-int(q[y,x])/64.
            if u<2 or u>=size_x-3:continue
            dst=int(u)
            selected=[(i,j) for i in range(y-2,y+3) for j in range(x-2,x+3)
                      if trust(i,j) and abs(int(q[y,x])-int(q[i,j]))<=80]
            count=sum(max(abs(i-y),abs(j-x))<=1 for i,j in selected)
            m=1+8*int(c[y,x]>>7)+16*int(sum(int(c[i,j]>>7) for i,j in selected)>=2)
            if count>=5 and len(selected)>=11:
                m+=2+4*int(count>=7 and len(selected)>=18)
                v,u0=[],[]
                for a in (-2,0,2):
                    for z in (-2,0,2):
                        v.append(int(L[y+a,x+z]))
                        u0.append(int((1-u+dst)*int(R[y+a,dst+z])+(u-dst)*int(R[y+a,dst+z+1])+.5))
                m+=32*int(corr(v,u0,2,2/3))+64*int(corr(v,u0,3,7/8))
                m+=128*int(min(np.var(v),np.var(u0))+1.e-8>=25)
            b[y,x]=m
    return b

def test():
    g=np.random.default_rng(2385)
    touched=0
    pop=set()
    for k in range(48):
        shape=(8+k%8,10+k*3)
        l=g.integers(0,256,shape,dtype=np.uint8)
        r=g.integers(0,256,shape,dtype=np.uint8)
        q=g.integers(0,65536,shape,dtype=np.uint16)
        c=g.integers(0,256,shape,dtype=np.uint8)
        if k%6:
            delta=k%4+1
            r=np.roll(l,-delta,1)
            q[:]=64*delta
            if k%6==1:r=255-r
            if k%6==2:l[:]=r[:]=99
            if k%6==3:
                q[:]=q+g.integers(0,64,shape,dtype=np.uint16)
                q[2::5,2::3]=65535
            if k%6==4:
                q[2::3,::3]=q[2::3,::3]+80
                q[3::3,::3]=q[3::3,::3]+81
                c[1::3,1::3]=0
                r[::3,:]=255
            if k%6==5:
                q[1::5,1::3]=6143
                q[0::5,1::3]=6144
                q[2::5,1::3]=0
                q[3::5,1::3]=1
            c=(c&0xef)|2
            if k%3:c[::3,::3]=18
        planes=(l,r,q,c)
        if k%2==0:planes=tuple(p[::-1] for p in planes)
        for p in planes:p.setflags(write=False)
        exp=reference(*planes)
        got=w.observe(*planes)
        np.testing.assert_array_equal(exp,got)
        for name,valid in w.masks(got).items():
            assert valid.dtype==np.bool_ and not np.any(valid&((got&3)!=3)),name
        pop.update(map(int,np.unique(got)))
        touched+=got.size
    # Explicit confidence / variance boundary patterns, including no refined support.
    for scale in (1,2,3,4,5,7,20,127):
        for good in (False,True):
            l=(np.indices((16,36))[1]%3*scale).astype("u1")
            r=np.roll(l,-1,1)
            q=np.full(l.shape,64,dtype="u2")
            c=np.full_like(l,2)
            if good:c[::2,::2]|=128
            c[::2,13:]=18
            c[::2,23:]=2
            c[2,4]=130
            got=w.observe(l,r,q,c)
            np.testing.assert_array_equal(reference(l,r,q,c),got)
            pop.update(map(int,np.unique(got)))
            touched+=got.size
    assert 255 in pop and 0 in pop and len(pop)>16
    bad=[(l,r,c,c),(l,r,q[:,:-1],c),(l,r,q,c[:,::-2]),(l,r,q[...,None],c),
         (l,r,q.astype("i4"),c),tuple(p[:5] for p in planes)]
    for case in bad:
        try:w.observe(*case)
        except ValueError:continue
        raise ValueError("invalid raster accepted")
    assert w.loaded().q6_bits(None,None,None,None,8,8,None,64)==-1
    # One 720p stress box with max negative covariance.
    l=np.indices((720,1280),dtype="u2")[1].astype("u1")%3*100
    q=np.full(l.shape,64,dtype="u2")
    c=np.full_like(l,130)
    for r,expect in ((np.roll(l,-1,1),255),(255-np.roll(l,-1,1),159)):
        x=w.observe(l,r,q,c)
        assert (x[2:-2,3:-2]==expect).all()
    print("PASS",touched,len(pop),len(bad)+1,"bad inputs",2,"720p extremes",w.version())
if __name__=="__main__":test()
