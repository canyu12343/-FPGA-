"""Isolated planar front in stereo, no visible support or prescribed silhouette.

Independent engineering scene, not a cuboid or a camera-accuracy claim.
The positive labels are faces. Wall printing, clipping, occlusion, mismatched
eyes and no targets form controls. No private camera measurements.
"""
from dev_pixels import cv2,np,require
from bench_room import CAM,H,W,fetch


SURFACE=("kraft","charcoal","label","low","split_light")
CONTROL=("wall","left_cut","cover","other_eye")
BANDS=(510.,1020.,2010.,2950.)
N=4*len(SURFACE)
TOTAL=N+len(CONTROL)*len(BANDS)


def world(i):
    require(0<=i<TOTAL,"scene")
    rng=np.random.default_rng(2839950+i)
    k=i%4
    mode=(SURFACE+CONTROL)[i//4]
    # Independent translations in camera coordinates. A printed rectangle
    # on a larger coplanar wall is not a bounded free-standing target.
    z=BANDS[k]
    h,w=np.deg2rad(rng.uniform(-13.,13.,2))
    r=np.deg2rad(rng.uniform(-9.,9.))
    x=np.array([np.cos(w),0.,np.sin(w)])
    y=np.array([-np.sin(h)*np.sin(w),np.cos(h),np.sin(h)*np.cos(w)])
    a=np.cos(r)*x+np.sin(r)*y
    b=-np.sin(r)*x+np.cos(r)*y
    n=np.cross(a,b)
    near=[192.,294.,431.,510.][k]*rng.uniform(.85,1.1)
    extent=np.array([near,near*rng.uniform(.46,.82)])
    xyz=np.array([rng.uniform(-.115,.115)*z+.5*CAM["baseline_mm"],rng.uniform(-.090,.09)*z,z])
    if mode=="left_cut":xyz[0]=-.49*z
    return dict(mode=mode,band=k,index=i,axis=np.vstack((a,b,n)),center=xyz,wh=extent,
                shift=rng.uniform(-.24,.24),bias=rng.uniform(-7.,7.),blur=rng.uniform(.68,1.38))


def face(s,eye,uv):
    # Return the ray intersection depth and the actual printed coordinates.
    a,b,n=s["axis"]
    centre=s["center"]
    origin=np.array([eye*CAM["baseline_mm"],0.,0.])
    x=(uv[...,0]-CAM["cx"])/CAM["fx"]
    y=(uv[...,1]-CAM["cy"]+s["shift"]*eye)/CAM["fy"]
    z=((centre-origin)@n)/(n[0]*x+n[1]*y+n[2])
    def chart(v):
        return (origin-centre)@v+z*(v[0]*x+v[1]*y+v[2])
    return z,chart(a),chart(b)


def render(s,eye):
    r,c=np.indices((H,W))
    uv=np.stack((c,r),-1)
    depth,u,v=face(s,eye,uv)
    width,height=s["wh"]
    k=s["index"]
    kind=s["mode"]
    zone=(abs(u)<=.5*width)&(abs(v)<=.5*height)
    # Distant textured vertical wall with lower-frequency bands.
    bg=4960.
    p=(c-CAM["cx"])*bg/CAM["fx"]+eye*CAM["baseline_mm"]
    t=(r-CAM["cy"]+s["shift"]*eye)*bg/CAM["fy"]
    def draw(seed,x,y):
        return fetch(seed,x.ravel(),y.ravel()).reshape(H,W)
    luma=112.+15.*draw(312,p*.15,t*.15)+16.*np.sin(t*.005)
    if kind=="wall":luma=105.+16.*draw(312,u*.37,v*.37)
    x=u[zone];y=v[zone]
    grain=fetch(170+k,1.57*x,1.57*y)
    color,scale={"charcoal":(49.,6.),"label":(133.,7.),"low":(210.,2.)}.get(kind,(177.,12.))
    paint=color+scale*grain
    # A printed area can dominate the CCL proposal under automatic exposure.
    if kind!="low":
        label=(abs(x+.06*width)<.26*width)&(abs(y-.05*height)<.29*height)
        ink=(((x+14.*np.sign(y))%37<26)&((y%23.<5.)|(x%4.<1.6)))
        paint+=np.where(label,64.-119.*ink if kind in ("charcoal","label") else -65.*ink,0.)
    luma[zone]=paint
    if kind=="split_light":
        luma*=.61+1.34/(1.+np.exp(-u/11.))
    if kind=="cover":
        z=s["center"][2]*.55
        col=(c-CAM["cx"])*z/CAM["fx"]+eye*CAM["baseline_mm"]
        j=abs(col-.55*s["center"][0])<width*.093
        luma[j]=74.+20.*fetch(886,col[j],((r[j]-CAM["cy"]+eye*s["shift"])*z/CAM["fy"]))
    return cv2.GaussianBlur(luma.astype("f"),(9,9),s["blur"]+.08*eye),zone


def pairs(i):
    s=world(i)
    rng=np.random.default_rng(5388030+i)
    burst=np.empty((8,H,W,2),"u1")
    for eye in (0,1):
        state=world((i+7)%N) if s["mode"]=="other_eye" and eye else s
        view,mask=render(state,eye)
        y,x=np.nonzero(mask)
        if i<N:
            require(len(x)>100 and min(x.min(),W-1-x.max(),y.min(),H-1-y.max())>=8,"field of view")
        if s["mode"]=="left_cut":
            require(not len(x) or x.min()==0,"clip")
        for j in range(8):
            frame=view*(1.-eye*.047)*rng.uniform(.987,1.013)+s["bias"]*eye
            burst[j,:,:,eye]=np.clip(np.rint(frame+rng.normal(0.,1.81,frame.shape)),0,255).astype("u1")
    return burst
