"""Procedural development rig. No borrowed foreground, dataset or camera files.

Two independent ray intersections in physical millimetres. Truth leaves only
through benchmark code. Renders stay local, and are never shown as hardware.
"""
from functools import lru_cache
from dev_pixels import np, cv2

CAM = dict(fx=614., fy=614., cx=322., cy=228., baseline_mm=30.2, d_cx=0.)
H,W = 480,640
SCENES = ("print","low","narrow","offset")
NEG = ("bare","poster","cut","cover")


@lru_cache(3)
def texture(seed):
    rng = np.random.default_rng(7631+seed)
    result = np.zeros((1024,1024), "f")
    for amplitude,step in [(1.,4),(.65,16),(.35,64)]:
        field = rng.standard_normal((1024//step,1024//step)).astype("f")
        result += amplitude*cv2.resize(field,(1024,1024),interpolation=cv2.INTER_CUBIC)
    return result


def fetch(seed,x,y):
    def grid(t):
        return np.pad(t.astype("f"),(0,(-t.size)%512)).reshape(-1,512)
    return cv2.remap(texture(seed),grid(x),grid(y),cv2.INTER_LINEAR,
                     borderMode=cv2.BORDER_WRAP).ravel()[:len(x)]


def geometry(k):
    band = k%4
    style = SCENES[k//4] if k<16 else NEG[k-16]
    rng = np.random.default_rng(3917023+k)
    dist = [550.,1020.,1980.,2930.][band]
    high = [280.,405.,425.,405.][band]
    pitch = np.deg2rad([25.,16.,12.,10.][band]+rng.uniform(-1.,1.))
    roll = np.deg2rad(rng.uniform(-1.2,1.2))
    yaw = np.deg2rad(rng.uniform(25.,48.))*(1. if k//4%2 else -1.)
    x = np.array([np.cos(roll),np.sin(roll),0.])
    n = np.array([x[1]*np.cos(pitch),-x[0]*np.cos(pitch),-np.sin(pitch)])
    z = np.cross(n,x)
    length = [189.,306.,374.,437.][band]*rng.uniform(.92,1.12)
    width = length*(rng.uniform(.23,.33) if style=="narrow" else rng.uniform(.48,.68))
    height = length*rng.uniform(.59,.80)
    off = (0.49 if style=="cut" else rng.uniform(-.053,.053))*dist
    axes = np.stack([height*n,length*(-np.cos(yaw)*x+np.sin(yaw)*z),
                     width*(np.sin(yaw)*x+np.cos(yaw)*z)])
    elev = high-.5*height
    pos = np.array([CAM["baseline_mm"]*.5,0.,0.])
    mid = pos+off*x-elev*n+z*np.sqrt(dist**2-off**2-elev**2)
    truth = dict(dims=[length,width,height],center_mm=dist,xyz=mid.tolist(),
                 tilt_deg=float(np.rad2deg(pitch)),yaw_deg=float(np.rad2deg(yaw)),
                 axis=n.tolist(),band=band,style=style,height=high)
    return n,x,z,axes,mid-.5*axes.sum(0),truth


def render(k,eye):
    n,x,z,axes,base,truth = geometry(k)
    kind = truth["style"]
    pos = np.array([CAM["baseline_mm"]*eye,0.,0.])
    v,u = np.indices((H,W))
    dx = u.ravel()-CAM["cx"]
    residual = eye*(.31 if kind=="offset" else 0.)
    dy = v.ravel()-CAM["cy"]+residual
    rays = np.column_stack((dx/CAM["fx"],dy/CAM["fy"],np.ones_like(dx)))
    den = rays@n
    ground = (pos@n+truth["height"])/np.maximum(-den,1.e-6)
    back = np.full(len(rays),4900.)
    dist = np.minimum(back,ground)
    world = pos+dist[:,None]*rays
    gx,gz = world@x,world@z
    lit = 121.+31.*fetch(1,gx*.56,gz*.56)-14.*((gz%470.)<5.)
    lit[ground>back] = (82.+18.*fetch(2,gx*.18,world@n*.18))[ground>back]
    origin = ((pos-base)@axes.T)/(axes*axes).sum(1)
    vec = (rays@axes.T)/(axes*axes).sum(1)
    vec[np.abs(vec)<1.e-10] = 1.e-10
    a,b = -origin/vec,(1.-origin)/vec
    starts = np.minimum(a,b)
    depth = starts.max(1)
    seen = (depth>0.) & (depth<=np.maximum(a,b).min(1)) & (depth<dist)
    if kind=="bare":
        seen[:]=False
    if kind=="poster":
        center = base+.5*axes.sum(0)
        m = center[2]/rays[:,2]
        px,py = ((pos+m[:,None]*rays-center)@np.stack((x,n)).T).T
        seen = (np.abs(px)<truth["dims"][0]/2.) & (np.abs(py)<truth["dims"][2]/2.)
        lit[seen] = 171.+36.*fetch(3,px[seen],py[seen])+36.*(px[seen]>0.)
        depth = m
    elif seen.any():
        local = origin+depth[seen,None]*vec[seen]
        axis = starts[seen].argmax(1)
        uvw = local*np.linalg.norm(axes,axis=1)
        s = uvw[np.arange(len(axis)),np.where(axis==1,2,1)]
        t = uvw[np.arange(len(axis)),np.where(axis==0,2,0)]
        amp = 3.5 if kind=="low" else 13.
        grain = fetch(3,s*1.32,t*1.32)
        ink = ((s%71.<31.)&(t%79.<15.)&(np.sin(s*.9)>-.25))
        base_grey = [221.,189.,150.] if kind=="low" else [193.,161.,76.]
        lit[seen] = np.array(base_grey)[axis]+amp*grain-amp*3.2*ink
    dist[seen]=depth[seen]
    if kind=="cover":
        blocked = (np.abs(dx+eye*CAM["baseline_mm"]*CAM["fx"]/1170.)<46.) & (dy<220.)
        lit[blocked]=58.
        dist[blocked]=1170.
        seen[blocked]=False
    light = cv2.GaussianBlur(lit.reshape(H,W).astype("f"),(7,7),1.04)
    return light,(CAM["fx"]*CAM["baseline_mm"]/dist).reshape(H,W),seen.reshape(H,W)


def sequence(k,part):
    rng = np.random.default_rng(550040+17*k+part)
    a,disp,seen = render(k,0)
    b,_,_ = render(k,1)
    pairs = []
    for j in range(8):
        exposure = rng.uniform(.99,1.01)
        l = a*exposure+rng.normal(0.,1.65,a.shape)
        r = b*exposure*.97+6.+rng.normal(0.,1.85,b.shape)
        pairs.append(np.clip(np.rint(np.stack((l,r),-1)),0,255).astype("u1"))
    return np.asarray(pairs), disp, seen


if __name__=="__main__":
    for k in range(20):
        _,_,m = render(k,0)
        _,_,r = render(k,1)
        if k<16:
            for region in (m,r):
                y,x = np.nonzero(region)
                assert min(x.min(),y.min(),W-1-x.max(),H-1-y.max())>=12
        print(k,geometry(k)[-1]["style"],int(m.sum()),int(r.sum()))
