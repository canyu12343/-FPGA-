"""Project the screen grid through the measured cameras. In-memory synthetic test."""
from check_live_alignment import (geometry,summarize,DTYPE,cv2,np,require,field)


def board(cal):
    y,x=np.indices((480,640),dtype="f")
    uv=np.column_stack((x.ravel(),y.ravel()))
    raw=np.zeros((480,640),DTYPE)
    for eye,side in ((1,"left"),(2,"right")):
        K,D,R,P=[np.array(cal[k+str(eye)],float) for k in "KDRP"]
        raw_xy=cv2.undistortPoints(uv.reshape(-1,1,2),K,D,R=R,P=P).reshape(-1,2)
        for k,p in ((side,uv),("raw_"+side,raw_xy)):
            # Integrate each square over the unit aperture. Centre-only
            # sampling of a step would inject half a pixel of aliasing.
            def integral(t,span,limit):
                cell=np.floor(t)
                prev=np.clip(.5-(t-cell)*span,0.,1.)
                nxt=np.clip(.5-(cell+1.-t)*span,0.,1.)
                def signed(v):
                    active=(v>=0)&(v<limit)
                    return active.astype(float),np.where(active,1-2*(v%2),0.)
                return tuple(a*prev+b*(1.-prev-nxt)+c*nxt for a,b,c in
                    zip(signed(cell-1),signed(cell),signed(cell+1)))
            sx=P[0,0]*18./405.
            sy=P[1,1]*18./405.
            a,u=integral((p[:,0]-P[0,2]-P[0,3]/405.)/sx+5.,sx,10)
            b,v=integral((p[:,1]-P[1,2])/sy+3.5,sy,7)
            bright=(222.-.5*191.*(a*b+u*v)).reshape(480,640)
            raw[k]=cv2.GaussianBlur(np.rint(bright).astype("u1"),(5,5),.86)
    return raw


def run():
    cv2.setNumThreads(1)
    _,cal=field.manifest()
    x,y=np.meshgrid(np.arange(9)-4.,np.arange(6)-2.5)
    xyz=np.column_stack([x.ravel()*18,y.ravel()*18,np.full(54,501.),np.ones(54)])
    uv=[]
    for i in ("1","2"):
        p=xyz@np.array(cal["P"+i]).T
        uv.append(p[:,:2]/p[:,2:])
    v=geometry(uv,cal)
    require(v["status"]=="OK" and max(abs(v[k]-18.) for k in ("pitch_x_mm","pitch_y_mm"))<1.e-7,"scale")
    require(geometry(uv[::-1],cal)["status"]=="EYE_ORDER","swapped")
    require(geometry([uv[0],uv[1]+[0.,1.]],cal)["status"]=="REVIEW","displaced")
    f=board(cal)
    trial=summarize(f,cal,"checker")
    print(trial)
    require(trial["status"]=="OK" and trial["matches"]==54,"projected board")
    for k in ("raw","hardware"):
        require(abs(trial[k]["pitch_x_mm"]-18.)<.35 and
                abs(trial[k]["pitch_y_mm"]-18.)<.35,"synthetic pitch")
    f["right"].fill(110)
    require(summarize(f,cal,"checker")["status"]=="CHECK_HARDWARE","missing hardware")
    f["raw_right"].fill(110)
    require(summarize(f,cal,"checker")["status"]=="INCOMPLETE","missing camera")
    require(summarize(f,cal,"texture")["status"]=="INSUFFICIENT","plain")
    print("PASS synthetic raw versus rectified, order, scale, insufficient fields")


if __name__=="__main__":run()
