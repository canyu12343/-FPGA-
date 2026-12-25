"""Development only. Rank fixed filters using Q6, not image-space labels."""
from train_io import Path,ROOT,SIM,OUT,sha,get,store,require,stamp,np,cv2,sys
from stereo_material import inputs
from geometry_v10.plane_commands import preflight,plane_q6,reliable
import json
def pins():
    names=[Path(__file__),ROOT/"software/host_pc/geometry_v10/plane_commands.py",ROOT/"software/host_pc/observation_map_v9.py",
           ROOT/"software/host_pc/udp_contest_v9.py",ROOT/"software/host_pc/surface_ops_v9.py"]
    return {p.name:sha(p) for p in names}
def box(v,n):
    return cv2.boxFilter(v.astype("u1"),cv2.CV_16U,(n,n),normalize=False,borderType=cv2.BORDER_CONSTANT)
def modes(q,c,cfg):
    p=plane_q6(cfg,q.shape)
    d=q.astype("i")-p
    on=(q<=6144)&(d>=cfg["margin"])
    active=reliable(q,c)&(p>=cfg["floor"])
    m=on&active
    yield "native",(q<=6144)&(q>=576)
    yield "desk",on
    yield "supported",m
    for n,choices in ((5,(15,19)),(7,(25,32,37)),(9,(52,))):
        hits=box(m,n)
        for k in choices:
            v=m&(hits>=k)
            r=n//2
            v[:r]=False
            v[-r:]=False
            v[:,:r]=False
            v[:,-r:]=False
            yield f"k{n}_{k}",v
    # Hysteresis: stronger pixels provide evidence while weak pixels can
    # connect their components. The centroid still uses measured codes.
    weak=active&(d>=max(2,cfg["margin"]//2))
    h=box(m,7)
    w=box(weak,7)
    for k,t in ((24,34),(20,35),(15,36)):
        v=weak&(h>=k)&(w>=t)
        v[:3]=False
        v[-3:]=False
        v[:,:3]=False
        v[:,-3:]=False
        yield f"dual{k}_{t}",v

def proposal(m,q,cam,minimum=128):
    new=m.copy()
    new[1:]&=~m[:-1]
    new[:,1:]&=~m[:,:-1]
    starts=int(new.sum())
    data=dict(found=False,labels=starts,foreground=int(m.sum()))
    if starts>255:return dict(data,reason="labels")
    if starts<1:return dict(data,reason="empty")
    count,label,stats,centers=cv2.connectedComponentsWithStats(m.astype("u1"),connectivity=4)
    top=1+np.argmax(stats[1:,4])
    x,y,w,h,n=map(int,stats[top])
    if n<minimum:return dict(data,reason="area")
    sumd=int(q[label==top].sum())
    u,v=centers[top]
    z=cam["baseline_mm"]*cam["fx"]*n/(sumd/64.-n*cam["d_cx"])
    return dict(data,found=True,area=n,box=[x,y,x+w-1,y+h-1],xyz_mm=[(u-cam["cx"])*z/cam["fx"],
                (v-cam["cy"])*z/cam["fy"],z],competitors=int((stats[1:,4]>=minimum).sum()))
def survey(tag):
    require(tag in ("vga","matrix"),"unrecognized set")
    sig=pins()
    rows={}
    for k,h,(_,_,q,c),cam in inputs(tag):
        try:cfg=preflight(q,c,cam)
        except (ValueError,np.linalg.LinAlgError) as e:
            rows[k]=dict(src=h,reason=str(e),modes={})
            continue
        rows[k]=dict(src=h,plane=cfg,modes={name:proposal(m,q,cam) for name,m in modes(q,c,cfg)})
        if len(rows)%100==0:print(len(rows),flush=True)
    require(sig==pins() and len(rows)==(160 if tag=="matrix" else 572),"missing cases")
    name=f"locator_survey_{tag}_{stamp()}"
    print(name,store(SIM/(name+".json"),dict(tag=tag,sources=sig,rows=rows,train_only=True,physical=False)),flush=True)

if __name__=="__main__":
    for tag in sys.argv[1:]:survey(tag)
