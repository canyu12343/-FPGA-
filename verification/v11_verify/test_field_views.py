"""Analytic guard and projection checks. Does not open a receiver or window."""
from types import SimpleNamespace
import zlib,json
from facet_survey import check,DTYPE,require,m,np
from live_eyes import read_pair,compose
from live_fit import solve_once
from geometry_v11 import facet_view as view,relief,fixed_session as fs,panels


def reject(fn,*args):
    try:fn(*args)
    except ValueError:return
    raise AssertionError("accepted negative test")


def packet(meta,raw):
    t=json.dumps(meta).encode()
    return len(t).to_bytes(4,"little")+t+raw


def synthetic():
    cam=dict(fx=600.,fy=600.,cx=320.,cy=240.,baseline_mm=30.,d_cx=0.)
    g=SimpleNamespace(wire=SimpleNamespace(epoch=97,calib_id=55),cam=cam)
    raw=np.zeros((480,640),DTYPE)
    raw["raw_left"]=17;raw["raw_right"]=23; raw["left"]=78;raw["right"]=132
    raw["disp_q"]=32*64;raw["conf"]=130
    raw["disp_q"][250,320]=0
    raw["conf"][251,320]=146
    raw=raw.tobytes()
    crc=zlib.crc32(raw)
    meta=dict(frame=dict(crc=crc,id=8,epoch=97,cal=55,tick="321"),cam=cam,live=True,
        source="live",available=True,key="00000008-0000000000000141-%08x"%crc)
    buf=packet(meta,raw)
    require(read_pair(buf)==(meta,raw),"wrong camera payload")
    for mode,expected in ((0,(17,23)),(2,(78,132))):
        both=compose(raw,mode,640,480)
        require(both.size==(1292,480) and (both.getpixel((0,0)),both.getpixel((1291,479)))==expected
                and both.getpixel((646,250))==16,"crossed or stale eye")
    rec,d=check(buf,g)
    require(rec==meta and d[0][0,0]==78 and d[1][0,0]==132 and all(not a.flags.writeable for a in d),
            "wrong eyes or mutable capture")
    for x in (buf[:-1],buf[:-1]+bytes([buf[-1]^1]),packet(dict(meta,source="rigid"),raw),
              packet(dict(meta,live=False),raw),packet(dict(meta,available=False),raw),
              packet(dict(meta,frame=dict(meta["frame"],epoch=96)),raw)):
        reject(check,x,g);reject(read_pair,x)
    reject(check,packet(dict(meta,key="other"),raw),g)
    reject(check,packet(dict(meta,cam=dict(cam,fx=500.)),raw),g)
    require(solve_once(dict(meta,dim=True),d)==dict(reason="dim"),"published in dark")
    require(solve_once(dict(meta,dim=False,loc_ok=True,loc_error=True),d)==dict(reason="locator_fault"),
            "published in error")
    return cam,d


def geometry():
    cam,data=synthetic()
    z=cam["fx"]*cam["baseline_mm"]/32
    xyz,shade=view.points(data,cam,None)
    require(len(xyz)==480*640-2 and np.all(xyz[:,2]==z) and np.all(shade==78),"point count/depth")
    require(np.linalg.norm(xyz[240*640+320]-[0,0,z])<1e-9,"axis")
    # Ground plane and one rigid solid. Each synthetic exposure is the
    # nearest box/ground intersection on a calibrated pixel ray.
    n=panels.unit(np.array([0.,-.90,-.42]))
    b=310.
    W=np.cross(n,[1.,0.,0.])
    axis=np.stack((n*114.,[157.,0.,0.],W*83.))
    origin=np.array([-70.,0.,0.])+W*529.-b*n
    bits=np.column_stack([(np.arange(8)&i)>0 for i in (1,2,4)])
    corners=origin+bits@axis
    box=m.geometry([157.,83.,114.],corners,cam)
    table=(n,b,panels.tangent(n),tuple(cam[k] for k in m.PARAMS))
    v,u=np.indices(data[0].shape)
    rays=np.stack(((u-320)/600.,(v-240)/600.,np.ones_like(u)),axis=-1)
    d0=-18000.*(rays@n)/b
    floor=np.maximum(0,np.rint(64*d0)).astype("u2")
    flat=(*data[:2],floor,data[3])
    reject(relief.certify,box,flat,table,.04)
    local=axis/np.linalg.norm(axis,axis=1)[:,None]
    front=origin@local.T
    slopes=rays@local.T
    slopes[np.abs(slopes)<1.e-9]=1.e-9
    a0=front/slopes
    a1=(front+np.linalg.norm(axis,axis=1))/slopes
    near=np.minimum(a0,a1).max(2)
    hit=(near>0)&(near<np.maximum(a0,a1).min(2))
    q=floor.copy()
    q[hit]=np.rint(64*18000./near[hit]).astype("u2")
    d=(*data[:2],q,data[3])
    proof=fs.depth_proof(box,d,cam)
    score=relief.certify(box,d,table,.04)
    require(proof["cells"]>=6 and score["cells"]>=6,"missed true solid")
    left=view.registered(d,cam,box,0);right=view.registered(d,cam,box,1)
    plain=view.registered(d,cam,None,0)
    require(np.all(plain==78) and not np.array_equal(left,plain) and not np.array_equal(left,right),
            "eye projection")
    base,npts=view.cloud(d,cam,box)
    turned,n1=view.cloud(d,cam,box,.16,.30)
    zoomed,n2=view.cloud(d,cam,box,.16,.30,1.4)
    require(npts==n1==n2 and npts>100 and np.any(base!=turned) and np.any(zoomed!=turned),
            "camera transform altered evidence")
    reject(view.cloud,d,cam,box,.5,.5,-1.)
    empty=(*d[:3],np.zeros_like(d[3]))
    require(view.cloud(empty,cam,None)[1]==0,"filled invalid disparity")
    reject(relief.certify,box,empty,table,.1)
    print("PASS native framing and metric view",len(xyz),npts,score["cells"])


if __name__=="__main__":geometry()
