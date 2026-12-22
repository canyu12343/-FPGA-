"""Static hardware-like inputs. No field images or camera access."""
from hallway_replay import DTYPE,m,np,cv2,require
from geometry_v11 import field_support as support


def case(height,angle,roll=0.,seed=42):
    rng=np.random.default_rng(seed)
    fy=fx=613.
    cam=dict(fx=fx,fy=fy,cx=320.,cy=240.,d_cx=0.,baseline_mm=30.)
    t,r=np.deg2rad([angle,roll])
    n=np.array([np.sin(r)*np.cos(t),np.cos(r)*np.cos(t),np.sin(t)])
    y,x=np.ogrid[:480,:640]
    d=fx*cam["baseline_mm"]/height*(n[0]*(x-320.)/fx+n[1]*(y-240.)/fy+n[2])
    # A stationary, almost fronto-parallel wall and a vertical carton face.
    d=np.where(y<128,6.+.001*x,d)
    d=np.where((150<x)&(x<410)&(96<y)&(y<305),21.-.001*y,d)
    frames=[]
    for j in range(8):
        f=np.zeros((480,640),DTYPE)
        f["raw_left"]=120
        f["raw_right"]=110
        z=np.where(rng.random(d.shape)<.4,rng.uniform(1,80,d.shape),d+rng.normal(0,.11,d.shape))
        f["disp_q"]=np.clip(np.rint(64*z),0,6144).astype("u2")
        f["conf"]=np.where(rng.random(d.shape)<.45,194,2)
        frames.append(f)
    return frames,cam


def reject(frames,cam,allowed):
    try:support.estimate(frames,cam)
    except m.NUMERIC as exc:
        require(str(exc) in allowed,"unexpected fault "+str(exc))
        return
    raise ValueError("invalid input accepted")


def run():
    cv2.setNumThreads(1)
    require(list(support.measurable(np.array([-5.,0.,1.,2.,5.,140.]),18000.))==
            [False,False,False,False,True,False],"forward projective range")
    for h,theta,r in ((260.,21.,0.),(445.,11.,1.5),(410.,14.,-3.),(810.,25.,5.),(1050.,30.,4.)):
        frames,cam=case(h,theta,r)
        _,_,v=support.estimate(frames,cam)
        for trial in [v,*v["splits"]]:
            require(50<=trial["selected"]<=trial["eligible"]<=trial["total"],"invalid visibility count")
            if theta==11.:
                require(trial["eligible"]<trial["total"],"horizon did not mask distant rays")
        print(h,theta,round(v["height_mm"],2),round(v["down_deg"],2))
        require(abs(v["height_mm"]/h-1.)<.01 and abs(v["down_deg"]-theta)<.3,"tilt or height")
    f,cam=case(350.,16.)
    changed,_=case(710.,29.)
    reject(f[:4]+changed[4:],cam,["inconsistent_floor"])
    reject(f[1:],cam,["eight_native_frames_required"])
    f[2]["raw_right"][152:174,233:249]=215
    reject(f,cam,["moved_surface"])
    f[2]["raw_right"][:]=110
    for item in f:item["disp_q"][:]=1100
    reject(f,cam,["no_ground_direction"])
    for item in f:item["conf"][:]=2
    reject(f,cam,["sparse_confirmed_floor"])
    print("PASS supporting plane, independent halves, wrong order of poses, wall, motion and untrusted depth")


if __name__=="__main__":run()
