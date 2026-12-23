"""Vertical target resting on a support plane. No sensor images or labels.

A pinhole intersection in a calibrated camera frame. The lower background
naturally approaches the lens faster than the front. Controls replace that
smooth continuation with a closer opaque panel, or occlude across the face.
"""
from dev_pixels import np, cv2
from bench_room import CAM,H,W,fetch

MODES=("desk","pale","print","dark","half_light","stripe","bar","step","wall")
POSITIVE=MODES[:5]
N=len(POSITIVE)*4
TOTAL=len(MODES)*4


def plan(i):
    if not 0<=i<TOTAL:raise ValueError("unsupported")
    k=i%4
    side=MODES[i//4]
    rng=np.random.default_rng(71535+i)
    d=[523.,969.,1944.,2884.][k]
    b=[173.,262.,395.,517.][k]*rng.uniform(.87,1.08)
    h=b*rng.uniform(.57,.84)
    # The height of the camera is independent of the printed dimensions.
    arm=rng.uniform(165.,275.) if k==0 else rng.uniform(235.,406.)
    ang=np.arctan2(arm-h/2.,d)+rng.uniform(-.043,.043)
    yaw=rng.uniform(-.21,.21)
    down=np.array((0.,np.cos(ang),np.sin(ang)))
    forward=np.array((0.,-np.sin(ang),np.cos(ang)))
    x=np.array((1.,0.,0.))
    across=x*np.cos(yaw)-forward*np.sin(yaw)
    normal=np.cross(across,down)
    ctr=d*forward+down*(arm-h/2.)+x*(rng.uniform(-.07,.07)*d+.5*CAM["baseline_mm"])
    return dict(k=i,mode=side,wh=np.array([b,h]),down=down,across=across,normal=normal,
                ctr=ctr,forward=forward,camera_height=arm,vert=rng.uniform(-.2,.2),
                blur=rng.uniform(.80,1.29))


def rays(s,eye=0):
    y,x=np.indices((H,W))
    return np.stack([(x-CAM["cx"])/CAM["fx"],
           (y-CAM["cy"]+eye*s["vert"])/CAM["fy"],np.ones_like(y)],axis=-1)


def project(s):
    a,b=s["wh"]/2.
    points=s["ctr"]+np.array([[-a,-b],[a,-b],[a,b],[-a,b]])@np.stack([s["across"],s["down"]])
    return (points[:,:2]/points[:,2:])*[CAM["fx"],CAM["fy"]]+[CAM["cx"],CAM["cy"]]


def intersections(s,eye):
    r=rays(s,eye)
    h=s["camera_height"]
    n=s["normal"]
    left=np.array([eye*CAM["baseline_mm"],0.,0.])
    ctr=s["ctr"]
    f=(ctr-left)@n/(r@n)
    uv=r*f[...,None]+left-ctr
    u,v=uv@s["across"],uv@s["down"]
    b,g=s["wh"]/2
    box=(abs(u)<b)&(abs(v)<g)
    t=h/np.maximum(r@s["down"],1.e-6)
    # A tall upright wall behind the object limits the far field.
    bg=(s["ctr"]@s["forward"]+1760.)/(r@s["forward"])
    floor=t<bg
    z=np.minimum(bg,t)
    z=np.where(box,f,z)
    opaque=np.zeros(box.shape,bool)
    if s["mode"]=="wall":
        z=f.copy()
    elif s["mode"] in ("stripe","bar","step"):
        alt=.64*f
        pu=(alt[...,None]*r+left-.64*ctr)
        a=pu@s["across"]
        y=pu@s["down"]
        if s["mode"]=="stripe":opaque=abs(a)<.11*b
        if s["mode"]=="bar":opaque=abs(y)<.14*g
        if s["mode"]=="step":opaque=y>=.64*g
        z[opaque]=alt[opaque]
    return z,f,u,v,box,floor,opaque


def render(s,eye):
    z,_,u,v,box,floor,opaque=intersections(s,eye)
    r=rays(s,eye)
    x=r[:,:,0]*z+eye*CAM["baseline_mm"]
    t=z*(r@s["forward"])
    material=s["mode"]
    base=fetch(773,x.ravel()*.27,t.ravel()*.27).reshape(z.shape)
    luma=np.where(floor,188.+8.*base+14.*np.sin(.002*x),63.+9.*base)
    if material=="wall":
        luma=118.+12.*fetch(651,u.ravel()*.21,v.ravel()*.21).reshape(z.shape)
    a,b=u[box],v[box]
    ink=fetch(910+s["k"],.85*a,.85*b)
    level={"dark":34.,"pale":214.,"print":164.}.get(material,91.)
    inner=level+ink*(2.8 if material in ("dark","pale") else 12.)
    if material!="pale":
        w,h=s["wh"]
        region=(abs(a-.10*w)<.22*w)&(abs(b+.02*h)<.27*h)
        glyph=(((a+b*.06)%28.<24.)&((b%19.<5.)|(a%7.<1.3)))
        inner[region]=196.-129.*glyph[region]+13.*ink[region]
    luma[box]=inner
    if material=="half_light":
        luma*=.44+1.31/(1.+np.exp(-x/16.))
    luma[opaque]=116.+8.*base[opaque]
    return cv2.GaussianBlur(luma.astype("f"),(9,9),s["blur"]+.05*eye)


def render_pair(s):
    rng=np.random.default_rng(408305+s["k"])
    return tuple(np.clip(np.rint(render(s,i)*(1.-.11*i)+8.*i+
                 rng.normal(0.,1.67,(H,W))),0.,255.).astype("u1") for i in (0,1))


def fixture(s):
    z,f,u,v,box,_,_=intersections(s,0)
    raw=np.rint(CAM["baseline_mm"]*CAM["fx"]/z*64.).astype("u2")
    y,x=np.indices(z.shape)
    cross=(raw<6144)&(raw>=128)&(x-raw/64.>9.)
    q=np.where(cross,raw,np.uint16(0))
    c=195*cross.astype("u1")
    b,h=s["wh"]
    y,x=np.nonzero(box&(abs(u-.10*b)<.21*b)&(abs(v+.02*h)<.25*h))
    seed=dict(x0=int(x.min()),y0=int(y.min()),x1=int(x.max()),y1=int(y.max()),
              z_mm=np.median(f[y,x]))
    return q,c,seed
