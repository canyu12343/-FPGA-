"""Chart proposal and independent next-frame gate with known physical planes.

The independent stereo renderer supplies geometry and two luma exposures.
Only this test constructs the conspicuous printed area as a nominal CCL seed.
Perfect depth in this fixture isolates the optics, not the stereo core.
"""
from collections import Counter
import time
import upright_rig as rig
from dev_pixels import np,cv2,require
from geometry_v11 import measure
from geometry_v11.studio import chart_search as search,chart_sample as site,chart_refresh,tracking
from geometry_v11.quality import cloud_profile as xyz


def sample(index):
    scene=rig.world(index)
    cam=rig.CAM
    p,q=rig.pairs(index)[[0,1]]
    y,x=np.indices((480,640))
    z,u,v=rig.face(scene,0,np.stack([x,y],axis=-1))
    w,h=scene["wh"]
    inside=(abs(u)<.5*w)&(abs(v)<.5*h)
    kind=scene["mode"]
    if kind!="wall":z=np.where(inside,z,4960.)
    if kind=="cover":
        z0=scene["center"][2]*.55
        cross=abs((x-cam["cx"])*z0/cam["fx"]-.55*scene["center"][0])<w*.093
        z[cross]=z0
    yy,xx=np.nonzero(inside&(abs(u)<.23*w)&(abs(v)<.21*h))
    require(len(xx)>10,"seed area")
    seed=dict(x0=int(xx.min()),x1=int(xx.max()),y0=int(yy.min()),y1=int(yy.max()),
               z_mm=np.median(z[yy,xx]))
    raw=np.rint(cam["fx"]*cam["baseline_mm"]/z*64.).astype("u2")
    conf=np.full((480,640),195,dtype="u1")
    conf[x-raw/64.<9.]=0
    raw[conf==0]=0
    block=xyz.reference(raw,conf,xyz.coefficients(cam)).tobytes()
    def data(pair):
        return np.ascontiguousarray(pair[:,:,0]),np.ascontiguousarray(pair[:,:,1]),raw,conf
    return data(p),data(q),seed,block


def check():
    cv2.setNumThreads(1)
    metrics=[]
    failures=[]
    modes=Counter()
    timing=[]
    for i in range(rig.TOTAL):
        scene=rig.world(i)
        kind=scene["mode"]
        init,data,seed,wire=sample(i)
        t=time.perf_counter()
        result=search.hypothesis(init,rig.CAM,seed)
        acquired=time.perf_counter()-t
        issues=list(result["reasons"].values())
        box=point=None
        t=time.perf_counter()
        if result.get("plane"):
            try:
                face=chart_refresh.refit(data,rig.CAM,result["plane"],seed)
                if tracking.agree(face,result["plane"]):
                    box=site.confirm(data,rig.CAM,face)
            except measure.NUMERIC as exc:issues.append(str(exc))
        tracked=time.perf_counter()-t
        t=time.perf_counter()
        if result.get("site"):
            try:
                point=site.locate(data,rig.CAM,wire,result["site"])
            except measure.NUMERIC as exc:issues.append(str(exc))
        if box or point:
            if i>=rig.N:failures.append((i,kind,bool(box),bool(point)))
            else:
                modes["useful"]+=1
                if box:
                    modes["panels"]+=1
                    modes[result["method"]]+=1
                    metrics.append(100.*abs(np.array(box["observed"])/scene["wh"]-1.))
                if point:
                    modes["points"]+=1
                    z,u,v=rig.face(scene,0,np.array(point["record"]["uv"]))
                    require(np.all(abs(np.r_[u,v])<=.5*scene["wh"]),"outside object")
                    require(abs(point["record"]["xyz_mm"][2]/z-1.)<.003,"bad depth")
        if i<rig.N:
            timing.append(np.r_[acquired,tracked,time.perf_counter()-t]*1000.)
            if not box or not point:print(i,kind,"face",bool(box),"point",bool(point),issues)
    print("stages",np.round(np.median(timing,axis=0),3),"ms")
    print(dict(modes),"negative",failures)
    if metrics:print("L/H max",np.max(metrics,axis=0))
    require(not failures and modes["panels"]>=10 and modes["useful"]>=15, "insufficient coverage")
    require(np.max(metrics)<4., "false boundary")
    print("PASS optical controls")


if __name__=="__main__":
    check()
