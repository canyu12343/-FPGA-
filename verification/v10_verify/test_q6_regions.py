"""Exact scalar optical gates, odd strides, SIMD lane and chart parity."""
from train_io import np,sys,stamp,OUT,sha,Path,store,require,ROOT
from geometry_v10 import q6_regions as impl
import math,time

def python_bits(a,b,q,c):
    h,w=c.shape
    ok=(q>0)&(q<6144)&((c&18)==2)
    z=np.zeros_like(a)
    gt={}
    for y in range(6,h-6,4):
        for x in range(6,w-6,4):
            v=int(q[y,x])
            rx=x-v/64
            if not ok[y,x] or not 6<=rx<w-7:continue
            t=rx-int(rx)
            agree=0
            l=[]
            r=[]
            for d in range(-6,7,2):
                for e in range(-6,7,2):
                    agree+=int(ok[y+d,x+e] and abs(int(q[y+d,x+e])-v)<=64)
                    l.append(int(a[y+d,x+e]))
                    u=int(rx)+e
                    r.append(int(int(b[y+d,u])*(1-t)+int(b[y+d,u+1])*t+.5))
            lc=np.subtract(l,np.mean(l))
            rc=np.subtract(r,np.mean(r))
            var=min(np.std(l),np.std(r))
            corr=np.dot(lc,rc)/max(1.e-30,np.linalg.norm(lc)*np.linalg.norm(rc))
            good=agree>=14 and var+1.e-10>=2 and corr+1.e-10>=.625
            other=var+1.e-10>=1.25 and ((agree>=25 and corr+1.e-10>=.375)
                                        or (agree>=39 and corr+1.e-10>=.125))
            if good or other:gt[y,x]=(v,int(good))
    for y,x in zip(*np.where(ok)):
        y,x=int(y),int(x)
        v=int(q[y,x])
        if y==0 or y+1==h or x==0 or x+1==w or v>x*64:continue
        n=sum(int(ok[i,j]) if abs(int(q[i,j])-v)<=64 else 0
              for i,j in ((y-1,x),(y+1,x),(y,x-1),(y,x+1)))
        code=min(3,n)<<6
        sy=y-(y-2)%4
        sx=x-(x-2)%4
        for ky in (sy,sy+4):
            for kx in (sx,sx+4):
                p=gt.get((ky,kx))
                if p and abs(p[0]-v)<=64:code+=1+8*p[1]
        z[y,x]=code
    return z

def check(planes,scalar):
    for a in planes:a.setflags(write=False)
    x=impl.observe(*planes)
    np.testing.assert_array_equal(x,impl.observe(*planes,scalar=True))
    if scalar:np.testing.assert_array_equal(x,python_bits(*planes))
    valid=impl.select(x)
    np.testing.assert_array_equal(valid,impl.masks(x)["pair"])
    q,c=planes[2:]
    require(not np.any(valid&~((q>0)&(q<6144)&((c&18)==2))),"untrusted")
    return x

def main(folder):
    g=np.random.default_rng(261711)
    values=set()
    tested=0
    for k in range(72):
        h,w=16+(k*13)%24,16+k*2+k%2
        shape=(h,w)
        l=g.integers(0,256,shape,dtype="u1")
        step=1+k%5
        r=np.roll(l,-step,1)
        q=np.full(shape,step*64,dtype="u2")
        c=g.integers(0,256,shape,dtype="u1")
        c=(c|2)&239
        if k%6==1:r=255-r
        if k%6==2:
            r[:]=l[:]=0
            q[1::3,::3]=6143
        if k%6==3:
            q[:]+=g.integers(0,64,shape,dtype="u2")
            q[::7,::9]=65535
            q[1::7,1::9]=65
            c[4::5,::2]=18
        if k%6==4:
            q[::4,::4]+=65
            q[1::4,::4]+=64
            q[2::4,::4]=6144
            c[::5]=0
        if k%6==5:
            q=g.integers(0,65536,shape,dtype="u2")
            q[::3,::2]=1
            c=g.integers(0,256,shape,dtype="u1")
        planes=(l,r,q,c)
        if k%3==0:planes=tuple(p[::-1] for p in planes)
        if k%7==0:planes=tuple(np.asfortranarray(p) for p in planes)
        x=check(planes,True)
        values.update(map(int,np.unique(x)))
        tested+=x.size
    require({0,228}.issubset(values) and len(values)>28,"insufficient states")
    for sample in ((l,r,c,c),(l,r,q[:,:-1],c),(l,r,q,c[:,::-2]),(l,r,q[...,None],c),
                   (l,r,q.astype("i4"),c),tuple(p[:5] for p in planes)):
        try:impl.observe(*sample)
        except ValueError:continue
        raise ValueError("invalid raster accepted")
    require(impl.loaded().cell_bits(None,None,None,None,16,16,None,256,0)==-1,"nulls")
    wide=0
    for w,h in ((1279,719),(1280,720),(641,480)):
        l=g.integers(0,256,(h,w),dtype="u1")
        r=np.roll(l,-96,1)
        q=np.full(l.shape,6143,dtype="u2")
        c=np.full(l.shape,130,dtype="u1")
        q[::7,::5]=0
        q[::13,1::5]=65535
        c[::5,::11]|=16
        x=check((l,r,q,c),False)
        require(not np.any(impl.select(x[:,:96])) and np.mean(impl.select(x))>.60,"range")
        wide+=x.size
    from confidence_charts_v10 import records
    charts=0
    for _,name,planes in records(folder,seeds=(261,)):
        charts+=check(planes,False).size
    print("PASS",tested,len(values),wide,charts,"pixels",impl.version())
if __name__=="__main__":main(*sys.argv[1:])
