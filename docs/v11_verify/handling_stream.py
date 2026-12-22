"""Calibrated analytic handling sequence on the unchanged E95 VGA video engine.

Development only. There is no file reader or sensor in this renderer. Depth,
validity, alarms, the proposal and Ethernet bytes come from the compiled RTL.
The program that produces the estimates never receives this geometry.
"""
import argparse,types
from contextlib import contextmanager
from dataclasses import dataclass
from adjacent_stream import context as original,wire,N,bus_geometry
from dev_pixels import Path,sha,cv2,np,require
from range_stream import DIST
from functools import lru_cache

# material, nominal sides, pitch, first and second yaw, x in units of Z,
# table level, box level, table and parcel contrast, read noise, residual px.
SETUPS=(
    ("mail",164,95,103,23,19,43,-.012,67,177,20,17,2., .00,.00),
    ("thin",149,53,73,29,-37,-16,.019,85,181,23,13,2., .00,.14),
    ("white",193,88,110,19,43,24,-.037,90,210,20,1.5,2.5, .03,-.18),
    ("reverse",207,119,135,24,-22,-42,.009,176,79,19,14,2.5, -.03,.13),
    ("desk",174,96,87,15,11,34,.014,116,144,31,21,3.5, .05,.22),
    ("tall",103,76,164,19,-44,-21,-.006,75,173,24,15,3., -.02,-.21))
NEGATIVE=("empty","poster","cropped","flat_print")
POS=len(DIST)*len(SETUPS)
TOTAL=POS+len(NEGATIVE)
H,W=480,640
START=15
END=39
TAG="handling_v11"
assert N==42


@dataclass(frozen=True)
class Situation:
    kind:str
    mode:str
    dims:tuple
    z:float
    pitch:float
    yaw:float
    x:float
    floor:float
    paper:float
    texture:float
    contrast:float
    noise:float
    dx:float
    dy:float
    desk:float
    atlas:int


def scenario(group,j):
    require(0<=group<TOTAL and 0<=j<N,"scenario index")
    negative=None if group<POS else NEGATIVE[group-POS]
    z=DIST[group//len(SETUPS)] if not negative else (1000 if negative!="cropped" else 500)
    item=group%len(SETUPS) if not negative else int(negative=="flat_print")+2
    kind,a,b,h,pitch,ya,yb,u,floor,paper,texture,contrast,noise,dx,dy=SETUPS[item]
    rng=np.random.default_rng(82317+group)
    mult=rng.uniform(.96,1.04,3)
    size=tuple(map(float,np.array([a,b,h])*mult))
    alpha=float(np.clip((j-START)/16.,0.,1.))
    mode="box" if 8<=j<=END else "empty"
    yaw=ya+alpha*(yb-ya)
    shift=(u+(.017 if item%2 else -.017)*alpha)*z
    level=float(z*np.sin(np.deg2rad(pitch))+size[2]/2.)
    if negative:
        if mode=="box":
            mode=negative
            if mode=="cropped":shift=.49*z
    elif j==40:
        # A different object enters the station. This must break the old
        # track. It is not a valid continuation with the original dimensions.
        mode="swap"
        size=(size[0]*.79,size[1]*.68,size[2]*.66)
        shift=.21*z
        yaw=11.
    return Situation(kind,mode,size,z,pitch,yaw,shift,floor,paper,texture,contrast,noise,dx,dy,level,group)


def pose(item):
    a,t=np.deg2rad([item.pitch,item.yaw])
    down=np.array([0.,np.cos(a),np.sin(a)])
    right=np.array([1.,0.,0.])
    along=np.cross(right,down)
    M=np.stack((right*np.cos(t)+along*np.sin(t),-right*np.sin(t)+along*np.cos(t),-down),axis=1)
    C=np.array([item.x,(item.desk-.5*item.dims[2]-item.z*down[2])/down[1],item.z])
    return C,np.asarray(item.dims),M,down,item.desk,item.mode=="empty"


def recipe(k):
    for j in range(N):
        yield "handling",j,scenario(k,j)


@lru_cache(maxsize=8)
def field(seed):
    rng=np.random.default_rng(134000+seed)
    planes=[]
    for sigma in (.72,1.84,5.25):
        a=rng.standard_normal((768,768),dtype="f")
        b=cv2.GaussianBlur(a,(0,0),sigma)
        planes.append(b/b.std())
    return .77*planes[0]+.44*planes[1]+.32*planes[2]


def grain(atlas,x,y,scale):
    # Material coordinates and constant length per texel. Neither eye is
    # warped from its partner. A desk point keeps the same intensity.
    u=(x*scale+123.5).astype("f")
    v=(y*scale+310.5).astype("f")
    return cv2.remap(atlas,u,v,cv2.INTER_LINEAR,borderMode=cv2.BORDER_WRAP)


def rays(camera,k,residual):
    key=str(k+1)
    K,D,R=[np.array(camera[t+key]) for t in "KDR"]
    iy,ix=np.mgrid[0:2*H,0:2*W]
    coords=np.stack((ix,iy),axis=-1).astype("d").reshape(-1,1,2)*.5-.25
    # A small, repeatable mismatch of the installed calibration on the
    # second sensor. The estimator never receives these offsets.
    if k:coords-=residual
    xy=cv2.undistortPointsIter(coords,K,D,R,None,
            (cv2.TERM_CRITERIA_EPS|cv2.TERM_CRITERIA_MAX_ITER,32,1.e-12))
    return xy.reshape(2*H,2*W,2).astype("f").transpose(2,0,1).copy()


class Cycle:
    def __init__(self,camera,k):
        self.ca=camera
        self.group=k
        self.rng=np.random.default_rng(74033+k)
        self.index=0
        self.baseline=wire.fixture.cp.validated_camera(camera)["baseline_mm"]
        item=scenario(k,0)
        self.data=[self.background(item,eye) for eye in range(2)]
        self.cache={}

    def background(self,item,eye):
        x,y=rays(self.ca,eye,(item.dx,item.dy))
        a=np.deg2rad(item.pitch)
        c,s=map(np.float32,(np.cos(a),np.sin(a)))
        horizon=y*c+s
        z=np.float32(item.desk)/np.maximum(.02,horizon)
        ox=np.float32(eye*self.baseline)
        atlas=field(self.group)
        # The table ends at the rear wall. Its texture is independent of
        # that of the carton, including when the carton lies on its side.
        limit=np.float32(item.z*1.60+550.)
        log=grain(atlas,ox+x*z,z,.47)
        base=item.floor+item.texture*log
        far=limit<z
        if far.any():
            wall=grain(atlas,ox+x*limit,y*limit,.26)
            base[far]=134.+12.*wall[far]
        return x,y,ox,z,base,far

    def eye(self,item,which):
        x,y,ox,z,base,far=self.data[which]
        C,dims,M,down,_,empty=pose(item)
        img=base.copy()
        if not empty:
            start=(np.array([ox,0.,0.])-C)@M
            if item.mode in ("poster","flat_print"):
                # Flat desk ink with the same high-contrast silhouette.
                a=M[:,0]
                b=M[:,1]
                X=ox+x*z-C[0]
                Y=y*z-C[1]
                Z=z-C[2]
                u=a[0]*X+a[1]*Y+a[2]*Z
                v=b[0]*X+b[1]*Y+b[2]*Z
                mask=(abs(u)<.52*dims[0])&(abs(v)<.91*dims[1])&~far
                pattern=grain(field(58+self.group),u,v,.79)
                img[mask]=item.paper+item.contrast*pattern[mask]
            else:
                at=np.zeros_like(x)
                last=z.copy()
                surface=np.zeros_like(x,dtype="u1")
                for axis in range(3):
                    direction=M[0,axis]*x+M[1,axis]*y+M[2,axis]
                    inv=1./np.where(abs(direction)<1.e-7,1.e-7,direction)
                    r=(-.5*dims[axis]-start[axis])*inv
                    s=(.5*dims[axis]-start[axis])*inv
                    front=np.minimum(r,s)
                    surface[front>at]=axis
                    np.maximum(at,front,out=at)
                    np.minimum(last,np.maximum(r,s),out=last)
                mask=(at>0.)&(at<last)
                # A weak soft shadow is excluded from the true geometry.
                shadow=cv2.GaussianBlur(mask.astype("f"),(0,0),3.)
                img*=1.-.12*np.roll(shadow,(4,5),axis=(0,1))
                offset=(.18 if item.kind=="white" else 1.)
                for face,bias in enumerate((-23.,3.,26.)):
                    hit=mask&(surface==face)
                    if not hit.any():continue
                    q=at[hit]
                    pts=np.column_stack((x[hit]*q+ox,y[hit]*q,q))
                    u,v=((pts-C)@M)[:,[(face+1)%3,(face+2)%3]].T
                    # Avoid OpenCV's 32767 pixel map-axis bound.
                    chunks=[]
                    for i in range(0,len(u),16384):
                        chunks.append(grain(field(64+self.group),u[i:i+16384,None],v[i:i+16384,None],.72)[:,0])
                    lum=item.paper+bias*offset+item.contrast*np.concatenate(chunks)
                    if item.kind!="white":
                        stripe=(abs(u)<.27*dims[(face+1)%3])&(abs(v)<.22*dims[(face+2)%3])
                        ink=stripe&(np.mod(u+100.,9.5)<3.)
                        lum[ink]+=56. if item.paper<item.floor else -56.
                    img[hit]=lum
        # Sensor integration over a 2x2 footprint and a finite aperture.
        img=cv2.resize(img,(W,H),interpolation=cv2.INTER_AREA)
        return cv2.GaussianBlur(img,(5,5),.65+.10*which)

    def canvas(self,camera,label):
        require(self.ca is camera and label=="near","unexpected camera")
        item=scenario(self.group,self.index)
        require(wire.fixture.CASES[label]==item,"recipe disagreement")
        self.index+=1
        if item not in self.cache:
            self.cache={item:np.stack([self.eye(item,eye) for eye in range(2)],axis=2)}
        mean=self.cache[item]
        dev=np.sqrt(item.noise**2+.012*np.maximum(0.,mean))
        gain=self.rng.uniform(.996,1.004)*np.array([1.,.982],dtype="f")
        src=mean*gain+dev*self.rng.standard_normal(mean.shape,dtype="f")
        # Quantize exactly as the RGB565 camera reader does on neutral RGB.
        v=np.clip(np.rint(src),0,255).astype("u2")
        return ((v//8*8+v//32+v//4*4+v//64)//2).astype("u1")


def context(key):
    d,exe,fmt,grid,cam,proof=original(key)
    return d,exe,fmt,grid,cam,dict(proof,experiment=TAG,trajectory=sha(Path(__file__)),n=N)


@contextmanager
def exposure(camera,k):
    old=wire.fixture.canvas
    s=Cycle(camera,k)
    try:
        wire.fixture.canvas=s.canvas
        yield types.FunctionType(wire.batch.__code__,
            dict(wire.batch.__globals__,recipe=recipe,N=N,scene=bus_geometry),wire.batch.__name__)
    finally:wire.fixture.canvas=old


def run(key,label,groups):
    require(label.startswith("Handle") and len(set(groups))==len(groups),"handling series")
    cv2.setNumThreads(1)
    dest=wire.folder(label)
    dest.mkdir(exist_ok=True,parents=True)
    wire.mi.build()
    ctx=context(key)
    for k in groups:
        with exposure(ctx[4],k) as batch:batch(dest,k,ctx)
    print("COMPLETE",label,groups)


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("flight")
    cli.add_argument("label")
    cli.add_argument("--groups",nargs="+",type=int,choices=range(TOTAL),default=list(range(TOTAL)))
    opts=cli.parse_args()
    run(opts.flight,opts.label,opts.groups)
