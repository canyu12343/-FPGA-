"""Fail-closed tests for spatial motion exclusion without a live device."""
import hashlib
from dev_pixels import cv2,np,require
from udp_contest_v9 import DTYPE
from geometry_v11 import burst
from geometry_v11.quality import scoped_motion as motion
from geometry_v11.optics import native


def grid(left=0,right=0):
    yy,xx=np.mgrid[0:31,0:41]
    return np.stack([xx*256+left,yy*256,xx*256+right,yy*256],axis=2).astype("<i2").tobytes()


def expect(reason,call,*args):
    try:call(*args)
    except ValueError as exc:
        require(str(exc)==reason,str(exc)+" != "+reason)
    else:raise AssertionError("no veto "+reason)


def packet():
    f=np.full((8,480,640),100,dtype=DTYPE)
    f["conf"]=0xc3  # reliable and both native confidence bits set
    f["disp_q"]=30*64
    return f


def box(x,y):
    taps=[[x+t,y+w] for t in (0,40) for w in (0,30)]
    return taps+[[u+5,v-5] for u,v in taps]


def tests():
    cv2.setNumThreads(1)
    expect("grid_bytes",motion.Rays,b"x"*821)
    rays=motion.Rays(grid())
    test=np.zeros((480,640),np.uint8)
    test[48,133]=1
    match=rays.project(test,0)
    require(match.sum()==4 and match[47:49,132:134].all(),"source taps")
    biased=motion.Rays(grid(19,-36))
    for e,x in enumerate([132,136]):
        m=biased.project(test,e)
        require(m.sum()==4 and m[47:49,x-1:x+1].all(),"fractional grid shift")
        require(not m[479].any(),"bottom padding")
    f=packet()
    expect("globally_static",motion.inspect,f,rays)
    expect("motion_inputs",motion.inspect,f[1:],rays)
    for k in range(8):
        f["raw_right"][k,30:45,45:62]+=70
        zone=motion.inspect(f,rays)
        require(zone.excluded[37,45:157].all() and not zone.excluded[37,182:280].any(),
                "right eye D96 footprint")
        require(zone.retained<=1. and zone.maximum>7.,"moving patch")
        f["raw_right"][k,30:45,45:62]-=70
    f["raw_left"][0,70:80,100:113]+=20
    f["raw_right"][2,102:115,80:92]+=24
    f.flags.writeable=False
    digest=hashlib.sha256(f).digest()
    hot=motion.inspect(f,rays)
    require(hot.maximum==burst.check([(a["raw_left"].copy(),a["raw_right"].copy()) for a in f]),
            "motion mismatch")
    require(hot.excluded[75,107] and hot.excluded[109,180],"missing eye")
    safe=box(300,230)
    hot.disjoint({"left":safe,"right":box(246,225)})
    for name in ("left","right"):
        for x,y in ((100,70),(174,105),(206,112)):
            model=dict(left=safe,right=safe)
            model[name]=box(x,y)
            expect("motion_at_object",hot.disjoint,model)
    for poly in ([[-1,2]]*8,box(610,250),[],[[1.,np.nan]]*8):
        expect("clipped_hull",hot.disjoint,dict(left=safe,right=poly))
    old=native.Evidence(f)
    fresh=hot.evidence(f)
    for a,b in ((old.pairs,fresh.pairs),(old.pool,fresh.pool),
                (old.observed[1],fresh.observed[1])):
        require(a[...,hot.excluded].any() and not b[...,hot.excluded].any() and
                np.array_equal(a[...,~hot.excluded],b[...,~hot.excluded]),"mask only")
    require(np.array_equal(old.med,fresh.med) and digest==hashlib.sha256(f).digest(),
            "measurement mutated")
    del f,old,fresh
    f=packet()
    f["raw_right"][4]+=7
    expect("global_lighting_change",motion.inspect,f,rays)
    f["raw_right"][4]-=7
    f["raw_left"][0,120:270,90:360]+=50
    expect("broad_motion",motion.inspect,f,rays)
    gen=np.random.default_rng(20261223)
    for amp in (1,3,9,15,31):
        a,b=gen.integers(110-amp,110+amp,(2,480,640),dtype="u1")
        a[220:236,387:398]+=70
        require(abs(motion.footprint(a,b)[0]-burst.change(a,b))<1.e-12,"global score")
    print("PASS both eyes, 8 positions in time, ray direction, margin, masked votes, immutability and lighting")


if __name__=="__main__":tests()
