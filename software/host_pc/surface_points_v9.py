"""Second, separately marked layer of *observed* low-contrast samples.

All coordinates are those of trusted FPGA pixels. There is no hole fill,
depth regression or size inference here. Affine disparity on a local plane
predicts that opposing disparities sum to twice the centre. This checks
curvature and support, not the absolute accuracy of a textureless match.
"""
from raw_surface_v9 import np,cv2,masks,vertices,require,DT,NMIN
from udp_contest_v9 import reliable

VERSION="OSC9-observed-context-1"


def support(code,core):
    if code.ndim!=2 or code.shape!=core.shape:raise ValueError("inconsistent_core")
    # Non-positive sentinels are not observations. A missing neighbour casts
    # no vote. No update is fed back into the remaining votes.
    h,w=code.shape
    q=np.where(core,code,0).astype("i4")
    s=np.pad(q,4)
    def at(x,y):return s[4+y:4+y+h,4+x:4+x+w]
    votes=[]
    for radius in (2,4):
        links=np.zeros((h,w),"u1")
        diagonal=2 if radius==2 else 3
        for x,y in ((radius,0),(0,radius),(diagonal,diagonal),(diagonal,-diagonal)):
            a,b=at(x,y),at(-x,-y)
            # Residual of the measured centre against a symmetric interpolation
            # in disparity. 8 codes = 1/8 px. Restrict abrupt occlusion steps.
            scale=np.maximum(16,q//64)*radius
            links+=(a>0)&(b>0)&(abs(a-b)<=2*scale)&(abs(a+b-2*q)<=16)
        votes.append(links)
    return core&(votes[0]>=3)&(votes[1]>=2)


def moments(img):
    s=img.astype("f")
    avg=cv2.boxFilter(s,-1,(5,5),borderType=cv2.BORDER_REPLICATE)
    var=cv2.boxFilter(s*s,-1,(5,5),borderType=cv2.BORDER_REPLICATE)-avg*avg
    return avg,np.maximum(var,0.)


def radiometry(left,right,q,c):
    # Robust two-parameter brightness correction. Fit on decimated textured
    # pairs from this frame only. A bad gain or offset disables this layer.
    a=left[4:-4:8,4:-4:8].astype("f")
    d=q[4:-4:8,4:-4:8]
    ok=reliable(d,c[4:-4:8,4:-4:8])
    yy,xx=np.indices(d.shape,dtype="f")*8.+4.
    xr=xx-d.astype("f")*(1./64.)
    b=cv2.remap(right,xr,yy,cv2.INTER_LINEAR).astype("f")
    use=ok&(xr>=3)&(a>=5)&(a<=250)&(b>=5)&(b<=250)
    if use.sum()<150:return None
    u=b[use].astype(float)
    v=a[use].astype(float)
    if np.ptp(np.percentile(u,[10,90]))<16:return None
    gain=1.
    bias=np.median(v-u)
    for _ in range(3):
        e=v-gain*u-bias
        sigma=max(1.,1.4826*np.median(abs(e-np.median(e))))
        good=abs(e)<3.*sigma
        if good.sum()<100:return None
        x=u[good]
        y=v[good]
        center=x-x.mean()
        gain=float((center*y).sum()/max(1.,(center*center).sum()))
        bias=float(y.mean()-gain*x.mean())
    if not (.65<=gain<=1.5 and abs(bias)<=48 and sigma<=16):return None
    return gain,bias,sigma


def compatible(left,right,q,sl,hint):
    if hint is None:return np.zeros(q[sl].shape,bool)
    gain,bias,sigma=hint
    a,t=moments(left)
    b,w=moments(right)
    v,u=np.indices(q[sl].shape,dtype="f")
    v+=sl[0].start
    u+=sl[1].start
    xr=u-q[sl].astype("f")/64.
    mu=gain*cv2.remap(b,xr,v,cv2.INTER_LINEAR)+bias
    var=gain*gain*cv2.remap(w,xr,v,cv2.INTER_LINEAR)
    in_frame=(xr>=2)&(v>=2)&(u<left.shape[1]-2)&(v<left.shape[0]-2)
    # Flat or nearly flat in BOTH eyes, adequate headroom in both. Never
    # use poor correlation on a textured patch as low-contrast evidence.
    dim=(t[sl]<=25.)&(var<=25.)&((t[sl]<9.)|(var<9.))
    return in_frame&dim&(a[sl]>5.)&(a[sl]<250.)&(abs(mu-a[sl])<=max(3.,min(12.,2.*sigma)))


def layers(left,right,q,c,cam,loc):
    sl,group=masks(left,right,q,c,cam,loc)
    core=group["spatial"]
    hard=group["confirmed"]
    patch=support(q[sl],core)
    hint=radiometry(left,right,q,c)
    weak=compatible(left,right,q,sl,hint)
    extra=patch&weak&~hard
    require(not np.any(extra&~reliable(q[sl],c[sl])),"untrusted_context")
    return sl,dict(confirmed=hard,coherent=patch&hard,extension=extra,combined=hard|extra)


def extract(left,right,q,c,cam,loc):
    sl,s=layers(left,right,q,c,cam,loc)
    data=vertices(left,q,c,cam,sl,s["combined"])
    marks=s["confirmed"][s["combined"]].astype("u1")+s["coherent"][s["combined"]].astype("u1")
    require(len(data)==len(marks) and data.dtype==DT,"layer_order")
    return data,marks
