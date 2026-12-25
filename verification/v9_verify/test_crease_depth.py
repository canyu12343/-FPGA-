"""Independent planar disparity fixtures, no datasets or precomputed box labels."""
from grid_precision import cv2,np
from crease_depth_v9 import strips,base,panels


def run():
    cam=dict(fx=612.,fy=612.,cx=319.5,cy=239.5,baseline_mm=30.397,d_cx=.1875)
    normal=np.array([0.,-np.sqrt(.75),-.5])
    height=90.
    center=np.array([0.,0.,650.])
    gap=height/2-normal@center
    scene,noise=base(None,None,cam,(normal,gap,.035))
    q=np.r_[scene[2].T@center,.63,155.,112.,height]
    uv,faces=panels(q,*scene,0)
    right,others=panels(q,*scene,1)
    edges=[tuple(sorted(set(side)&{1,3,5,7})) for side in faces[1:]]
    assert len(edges)==2 and len(others)==3
    y,x=np.indices((480,640),dtype=float)
    disp=-(normal[1]*(y-cam["cy"])/cam["fy"]+normal[2])*cam["fx"]*cam["baseline_mm"]
    encode=lambda d:np.rint((d+.1875)*64.).astype("<u2")
    top=encode(disp/(gap-height))
    desk=encode(disp/gap)
    c=np.full_like(top,2,dtype=np.uint8)
    errors=0
    for edge in edges:
        def obs(q6,conf=c,at=edge):return strips(q6,conf,q,scene,at,(0.,0.),noise,.95)
        g=obs(top)
        assert g["support"] and g["qualified"]==g["verified"] and not g["flat"]
        f=obs(desk)
        assert not f["support"] and f["flat"]>0
        for case in (top+np.uint16(64),np.zeros_like(top),np.full_like(top,65535)):
            assert not obs(case)["support"]
        for status in (c&0,c|16):
            assert not obs(top,status)["support"]
        a,b=uv[list(edge)]
        keep=c.copy()
        keep[(x-a[0])*(b[0]-a[0])+(y-a[1])*(b[1]-a[1])>.40*np.sum((b-a)**2)]=0
        assert not obs(top,keep)["support"]
        errors+=7
    for edge in ((0,1),(3,5),*sorted({(1,3),(1,5),(3,7),(5,7)}-set(edges))):
        try:strips(top,c,q,scene,edge,(0.,0.),noise,.95)
        except ValueError:errors+=1
        else:raise AssertionError("accepted exterior or invalid edge")
    assert errors==18
    print("PASS two internal creases; 18 confounders rejected")


if __name__=="__main__":run()

