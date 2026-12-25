"""Deterministic engineering matrix for stress-testing camera to box geometry.

Two optical centres intersect a ground plane and a rectangular prism in
millimetres. A planar poster, walls, a closer sheet and edge crops are separate
controls. Nothing here consumes any field photo, blind input or labelled size.
Do not include these tests in a camera accuracy or competition benchmark.
"""
from dev_pixels import np,cv2
from bench_room import fetch, H, W, CAM

MATERIAL=("kraft","dark","pale","tape","narrow")
CONTROL=("empty","poster","crop_left","crop_right","obstruct","other_eye")
RANGE=(500.,1000.,2000.,3000.)
N=8*len(MATERIAL)
SIZE=N+4*len(CONTROL)


def world(index):
    assert 0<=index<SIZE
    tier=index%4
    positive=index<N
    mode=MATERIAL[index//8] if positive else CONTROL[(index-N)//4]
    rng=np.random.default_rng(12052262+index)
    grade=(index//4)%2
    dist=RANGE[tier]
    head=np.radians([24.,15.,11.,9.][tier]+rng.uniform(-1.5,1.5))
    roll=np.radians(rng.uniform(-1.5,1.5))
    side=np.radians([28.,43.][grade]+rng.uniform(-3.,3.))*(1. if grade else -1.)
    right=np.array([np.cos(roll),np.sin(roll),0.])
    up=np.array([right[1]*np.cos(head),-right[0]*np.cos(head),-np.sin(head)])
    forward=np.cross(up,right)
    high=[244.,366.,414.,438.][tier]+rng.uniform(-10.,10.)
    L=[187.,292.,377.,478.][tier]*rng.uniform(.90,1.08)
    B=L*(rng.uniform(.23,.35) if mode=="narrow" else rng.uniform(.45,.69))
    T=L*rng.uniform(.49,.78)
    shift=rng.uniform(-.058,.058)*dist
    if mode.startswith("crop_"):shift=(.441 if tier<2 else .452)*dist*(-1. if mode=="crop_left" else 1.)
    ax=np.stack([T*up,L*(np.cos(side)*right+np.sin(side)*forward),
                      B*(-np.sin(side)*right+np.cos(side)*forward)])
    delta=high-.5*T
    center=np.array([.5*CAM["baseline_mm"],0.,0.])+right*shift-delta*up+forward*np.sqrt(dist**2-shift**2-delta**2)
    # Two combinations of blur, vertical parallax and lift. They vary across
    # materials and poses, not with a per-input threshold.
    return dict(center=center,axes=ax,position=center-.5*ax.sum(0),high=high,
                forward=forward,right=right,up=up,mode=mode,dimensions=[L,B,T],
                band=tier,positive=positive,yaw=float(np.degrees(side)),index=index,
                blur=rng.uniform(.83,1.39),ypx=rng.uniform(-.29,.29),light=rng.uniform(.78,1.12))


def render(spec,eye):
    half=CAM["baseline_mm"]
    position=np.array([eye*half,0.,0.])
    index=spec["index"]
    mode=spec["mode"]
    center,axis,up,right,forward=[spec[k] for k in ("center","axes","up","right","forward")]
    v,u=np.indices((H,W))
    v=(v.ravel()-CAM["cy"]+eye*spec["ypx"])/CAM["fy"]
    u=(u.ravel()-CAM["cx"])/CAM["fx"]
    ray=np.c_[u,v,np.ones_like(u)]
    ground=(up@position+spec["high"])/np.maximum(1.e-6,-ray@up)
    z=np.minimum(ground,5200.)
    p=position+ray*z[:,None]
    x,y=p@right,p@forward
    # Wood-like ground, seams, a more distant wall and a soft shadow.
    shade=128.+19.*fetch(13,x*.87,y*.63)+9.*fetch(14,x*.14,y*.09)
    shade-=(abs((x+83.)%440.-220.)<2.7)*23.+(abs((y-18.)%440.-220.)<2.7)*23.
    width=spec["dimensions"][0]
    if mode not in ("empty","poster"):
        shade-=27.*np.exp(-((x-center@right-.24*width)**2+(y-center@forward-.12*width)**2)/(.45*width)**2)
    wall=z==5200.
    if wall.any():shade[wall]=92.+16.*fetch(12,x[wall]*.21,(p[wall]@up)*.17)
    origin=(position-spec["position"])@axis.T/np.sum(axis*axis,axis=1)
    dirs=ray@axis.T/np.sum(axis*axis,axis=1)
    dirs[abs(dirs)<1.e-12]=1.e-12
    r0,r1=-origin/dirs,(1.-origin)/dirs
    entry=np.minimum(r0,r1)
    depth=entry.max(1)
    seen=(depth>0.)&(depth<z)&(depth<=np.maximum(r0,r1).min(1))
    if mode=="empty":
        seen[:]=False
    elif mode=="poster":
        # Vertical board of zero thickness, with a graphic fold.
        depth=((center-position)@forward)/np.maximum(1.e-8,ray@forward)
        loc=position+ray*depth[:,None]-center
        sx,sy=loc@right,loc@up
        seen=(abs(sx)<width*.5)&(abs(sy)<spec["dimensions"][2]*.5)&(depth<z)
        shade[seen]=115.+65.*(sx[seen]>0.)+15.*fetch(11,sx[seen],sy[seen])
    elif seen.any():
        local=(origin+depth[seen,None]*dirs[seen])*np.linalg.norm(axis,axis=1)
        f=entry[seen].argmax(1)
        row=np.arange(len(f))
        s=local[row,np.where(f==1,2,1)]
        t=local[row,np.where(f==0,2,0)]
        base={"dark":[77.,61.,34.],"pale":[220.,202.,181.]}.get(mode,[186.,154.,102.])
        grain={"dark":6.8,"pale":3.1}.get(mode,12.)
        light=np.take(base,f)+grain*fetch(40+index,1.35*s,1.35*t)
        if mode!="pale":
            ink=((s%93.<47.)&(t%67.<15.)&((s*1.8)%5.<2.7))
            light+=ink*(44. if mode=="dark" else -52.)
        if mode=="tape":
            light+=(abs(s%161.-57.)<11.)*54.
            light-=(np.minimum(s,t)<5.)*34.
        shade[seen]=light
    z[seen]=depth[seen]
    if mode=="obstruct":
        # Closer textured sheet straddles the centre, with a depth discontinuity.
        near=.55*RANGE[spec["band"]]
        cut=(abs(u*near+position[0]-center[0]*.55)<.085*width)&(z>near)
        shade[cut]=87.+24.*fetch(20,u[cut]*near+position[0],v[cut]*near)
        seen[cut]=False
    blur=spec["blur"]+.07*eye
    image=cv2.GaussianBlur(shade.reshape(H,W).astype("f"),(9,9),blur)
    return image,seen.reshape(H,W)


def sequence(i,group):
    spec=world(i)
    a,left=render(spec,0)
    b,right=render(world((i*7+2)%N) if spec["mode"]=="other_eye" else spec,1)
    if spec["positive"]:
        for mask in left,right:
            y,x=np.nonzero(mask)
            assert min(x.min(),W-1-x.max(),y.min(),H-1-y.max())>=7,i
    if spec["mode"].startswith("crop_"):
        assert any(mask[:,[0,-1]].any() for mask in (left,right)),i
    rng=np.random.default_rng(70304821+i*51+group)
    out=np.empty((8,H,W,2),"u1")
    for j in range(8):
        gain=spec["light"]*rng.uniform(.993,1.007)
        for k,img in enumerate((a,b)):
            mono=img*gain*(1.-.046*k)+6.*k+rng.normal(0.,1.7,img.shape)
            out[j,:,:,k]=np.clip(np.rint(mono),0.,255.).astype("u1")
    return out


def schedule():
    for i in range(SIZE):
        yield i,0
        if i<N:yield i,1
