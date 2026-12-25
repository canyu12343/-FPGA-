"""Numerical comparison, hard invalid controls and witnessed depth counts."""
from dev_pixels import np,cv2,require,time
from geometry_v11 import table_native as tab,optical_native as exact,fixed_session as fs
from test_bench import cam,shape
from scipy.special import ndtr


def strips():
    rng=np.random.default_rng(402)
    size=1024
    x=(np.arange(-6.,7.)[None,:]+rng.uniform(-.5,.5,(size,1)))*rng.choice([-1.,1.],(size,1))*rng.uniform(.71,1,(size,1))
    desk=rng.uniform(25.,230.,(size,1))
    rise=rng.uniform(-3.,3.,(size,1))
    adj=rng.uniform(25.,230.,(size,1))
    shift=rng.uniform(-3.,3.,(size,1))
    bg=desk+rise*x
    for blur,noise,texture in ((.4,1.,255.),(.65,3.2,20.),(.95,2.,0.),(1.35,4.,55.),(1.94,48.,240.)):
        values=bg+(adj-bg)*ndtr((x-shift)/blur)+rng.standard_normal(x.shape)*noise
        data=np.stack([x,values,bg,rise+np.zeros_like(x)],axis=2)
        kernel=tab.Profile(blur,noise,texture)
        t=time.perf_counter()
        a=exact.estimate(data,blur,noise,texture)
        t1=time.perf_counter()
        b=kernel.estimate(data)
        t2=time.perf_counter()
        diff=abs(a-b).max(0)
        def keep(x):return (x[:,1]>0)&(x[:,1]<1.)&(abs(x[:,2])>4.*noise)&(abs(x[:,0])<3.)
        print("strips",blur,"max",diff,"ms",round(1.e3*(t1-t),3),round(1.e3*(t2-t1),3))
        require(np.array_equal(keep(a),keep(b)) and diff[0]<1.e-4,"disagreement")
    for x in (np.full_like(data,np.nan),np.empty((0,13,4)),np.empty((4097,13,4))):
        try:kernel.estimate(x)
        except ValueError:pass
        else:raise AssertionError("should reject")
    print("PASS strip calibration and invalid inputs")


def witness():
    rng=np.random.default_rng(12)
    for i,ang in enumerate(range(-72,86,7)):
        box=shape(float(ang))
        # Generate the first intersection independently by testing triangles
        # on each face of the supplied cuboid in calibrated 3-D.
        xy=np.asarray(box["corners"])
        z=np.full((480,640),1.e4)
        for bit in (1,2,4):
            for side in (0,bit):
                group=np.where((np.arange(8)&bit)==side)[0]
                a=xy[group[0]]
                u,v=xy[group[1]]-a,xy[group[2]]-a
                uv=np.asarray(box["left"])[group]
                l,t=np.floor(uv.min(0)).astype(int)
                r,b=np.ceil(uv.max(0)).astype(int)
                y,x=np.mgrid[t:b,l:r]
                ray=np.stack([(x-cam["cx"])/cam["fx"],(y-cam["cy"])/cam["fy"],np.ones_like(x)],axis=-1)
                axis=np.cross(u,v)
                d=(a@axis)/(ray@axis)
                pt=ray*d[...,None]-a
                U,V=pt@u/(u@u),pt@v/(v@v)
                visible=(U>=0)&(U<=1)&(V>=0)&(V<=1)&(d>0)
                z[t:b,l:r]=np.minimum(z[t:b,l:r],np.where(visible,d,1.e5))
        code=np.rint(64.*(cam["fx"]*cam["baseline_mm"]/z+cam["d_cx"])).astype("u2")
        conf=np.where(rng.random(code.shape)<.2,0,130).astype("u1")
        inputs=(None,None,code,conf)
        ref=fs.depth_proof(box,inputs,cam)
        fast=tab.witness(box,inputs,cam)
        require(ref.keys()==fast.keys() and all(abs(ref[k]-fast[k])<1.e-8 for k in ref),"ray counts")
        for q,c in ((code//2,conf),(code,np.zeros_like(conf))):
            for fn in (fs.depth_proof,tab.witness):
                try:fn(box,(None,None,q,c),cam)
                except ValueError:pass
                else:raise AssertionError("unsupported depth")
    print("PASS",i+1,"poses, disparity mismatch and no valid witnesses")


if __name__=="__main__":
    require(tab.attach() and exact.attach(),"load both implementations")
    strips()
    witness()
