"""Same-frame desk model integration. Independent procedural VGA fixtures only."""
from box_fixture_v10 import mesh,intersect,np,bf
from test_box_tracker_v10 import check_q6,closed
from geometry_v10 import grounded_box_v10 as grounded
from geometry_v10 import box_support_v10 as support
import json,time
def scene(yaw=31.,pitch=25.,width=5.6,depth=2.9,height=3.2,dist=19.,offset=0.,*,empty=False,clip=False,roof=False,hide=False,mask=None,seed=1,vga=False):
    a,t=np.deg2rad([pitch,yaw])
    d=np.array([0,np.cos(a),np.sin(a)])
    r=np.array([1.,0.,0.])
    forward=np.cross(-d,r)
    M=np.stack((r*np.cos(t)+forward*np.sin(t),-r*np.sin(t)+forward*np.cos(t),-d),1)
    C=np.array([offset if not clip else 8.6,0.,dist])
    size=np.array((width,depth,height))
    b=C@d+.5*height
    def cast(uv,eye):
        O=np.array([eye,0.,0.])
        z,vis,side=intersect(uv,O,M,C,size)
        ray=np.column_stack(((uv-[320.,240.])/594.,np.ones(len(uv))))
        desk=np.minimum(230.,b/np.maximum(.0001,ray@d))
        if empty:vis[:]=False
        return np.where(vis,z,desk),vis,side
    rng=np.random.default_rng(seed)
    p,s=mesh(3)
    z,hit,k=cast(p,0)
    d0=594./z
    chk=p.astype(float)
    chk[:,0]-=d0
    z1,h1,_=cast(chk,1)
    active=(chk[:,0]>=2)&(abs(z1-z)<.05)&(hit==h1)&(d0<95)&(rng.random(len(z))>.09)
    if roof:active[hit&(k!=2)]=False
    if mask is not None:active[hit&(k==mask)]=False
    q6=np.zeros(len(z),np.uint16)
    q6[active]=np.rint((d0[active]+.072*rng.standard_normal(active.sum()))*64)
    xy,frame=mesh(2,offset=.5)
    eyes=[]
    for eye in (0,1):
        z,hit,k=cast(xy,eye)
        g=np.where(hit,np.array([128.,188.,222.])[k],66.)
        g+=rng.normal(0.,2.,len(g))
        eyes.append(np.clip(np.rint(g),0,255).astype('u1').reshape(frame))
    if hide:eyes[1][:]=59
    if vga:
        # Render a physical pair at the native sampling pitch, with a
        # finite optical PSF. Keep the sampled disparities on integer rays.
        from box_fixture_v10 import cv2
        rays,shape=mesh(1)
        full=[]
        for eye in (0,1):
            z0,h0,k0=cast(rays,eye)
            if eye==0:
                expected=594./z0
                check=rays.astype(float)
                check[:,0]-=expected
                z1,h1,_=cast(check,1)
                valid=(check[:,0]>2)&(abs(z0-z1)<.05)&(h0==h1)&(expected<95.)
                full_q=np.where(valid,np.rint((expected+rng.normal(0,.063,len(z0)))*64),0).astype('<u2').reshape(shape)
                full_q[::3,::3]=q6.reshape(s)
            lum=np.where(h0,np.array([128.,188.,222.])[k0],66.).astype("f").reshape(shape)
            lum=cv2.GaussianBlur(lum,(9,9),1.)
            full.append(np.clip(np.rint(lum+rng.normal(0.,1.,shape)),0,255).astype("u1"))
        return full_q,full,size
    return q6.reshape(s),eyes,size

def run():
    bf.native.attach()
    n=0;ok=0;ms=[];err=[];complete=0
    for t in (19,31,42):
        for y in (-55,-30,10,33,55):
            q,eyes,true=scene(yaw=y,pitch=t)
            start=time.perf_counter()
            f,reason=grounded.detect(q,*eyes)
            ms.append(1000*(time.perf_counter()-start))
            n+=1
            if not f:
                print("no fit",t,y,reason);continue
            check_q6(f,q)
            for section in f['extra']:check_q6(section,q)
            ok+=1
            if closed(f):
                dims=np.sort(f["lengths"]+[f["side"]["distance"]])
                err.append(100.*float(np.max(abs(dims/np.sort(true)-1.))))
                complete+=1
                v=np.asarray(f['corners'])
                assert np.max(abs((v-v[0])@f['axis']))<1e-6
                assert np.max(abs(grounded.project(v,support.NOMINAL)-f['poly']))<.001
                assert np.max(abs(grounded.project(v,support.NOMINAL,1)-f['rpoly']))<.001
            else:print("partial",t,y)
    print("ANALYTIC",ok,complete,n,"worst size",max(err,default=1.e6),"median ms",np.median(ms))
    assert complete>=11 and max(err)<10.
    tests=[dict(empty=True),dict(hide=True),dict(roof=True),dict(clip=True)]
    for case in tests:
        g,pair,_=scene(**case)
        face,reason=grounded.detect(g,*pair)
        print("guard",case,reason)
        assert not closed(face)
    zeros=np.zeros_like(g)
    assert grounded.detect(zeros,*pair)[0] is None
    print("PASS current-Q6 witnesses, mirrored projections, no fabricated faces")
if __name__=="__main__":run()
