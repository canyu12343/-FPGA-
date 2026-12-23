"""Check interpretation of confidence and occlusion, no image or trial geometry persists."""
from collections import Counter,defaultdict
import time
from dev_pixels import cv2,np,require
from live_binding import current
from geometry_v11 import measure
from geometry_v11.quality import cloud_input
from geometry_v11.studio import chart_search as scan, chart_envelope as line
from geometry_v11.studio import chart_contact as front


def study(data,cam,region,counts,stats):
    try:
        rotation=scan.axes(data,cam,region)
    except measure.NUMERIC as e:
        counts[str(e)]+=1
    else:
        lo,hi=np.percentile(region.xy@rotation,[.5,99.5],axis=0)
        for k,(a,s) in zip("LRTB",((0,-1),(0,1),(1,-1),(1,1))):
            try:line.signal(data,cam,region,rotation,lo,hi,a,s)
            except measure.NUMERIC as ex:counts[k+" "+str(ex)]+=1
            else:counts[k+" measured"]+=1
    q,c=data[2:]
    a,b,m=scan.coeff(cam,region.normal,region.distance)
    lo,hi=np.percentile(region.samples[:,:2],[2.,98.],axis=0)
    for dim in (0,1):
        l,h=lo[dim],hi[dim]
        s,t=lo[1-dim],hi[1-dim]
        pad=int(np.clip(.38*(h-l),18.,42.))
        axis=np.arange(max(0,int(l)-pad),min(q.shape[1-dim],int(h)+pad+1))
        ribs=np.rint(np.linspace(s+.2*(t-s),t-.2*(t-s),17)).astype(int)
        x,y=(axis[None,:],ribs[:,None]) if dim==0 else (ribs[:,None],axis[None,:])
        disp=q[y,x]/64.
        code=c[y,x]
        pred=a*x+b*y+m
        outer=(axis<l)|(axis>h)
        strong=((code&210)==194)
        axis_ok=((code&211)==195)
        ok=((code&18)==2)&(disp>=2.)&(disp<96.)
        agree=ok&(abs(disp-pred)<.5)
        far=ok&(pred-disp>1.)
        near=ok&(disp-pred>np.maximum(1.,.083*pred))
        for j,where in enumerate((~outer,axis<l,axis>h)):
            if not where.any():continue
            tag=("x","y")[dim]+(" inside"," lower"," upper")[j]
            stats[tag].append([100.*v[:,where].mean() for v in (agree,near,near&strong,
                 near&axis_ok,far,far&axis_ok,~ok)])
        for k,z in enumerate((near,near&strong,near&axis_ok)):
            counts[("x","y")[dim]+"_block_"+("all","filter","axes")[k]]+=int(
                front.blocked(z,code,disp,pad))
        if (near&axis_ok).any():
            stats["excess"].append(np.percentile((disp-pred)[near&axis_ok],[10,50,90]))


def run():
    cv2.setNumThreads(1)
    _,geom,grid=current()
    require(geom.wire.epoch==99,"hardware")
    cam=measure.camera(geom)
    counts=Counter()
    stats=defaultdict(list)
    prev=None
    with cloud_input.live(geom,grid) as rx:
        end=time.perf_counter()+24.
        while time.perf_counter()<end and counts["chart"]<31:
            rx.drain()
            _,ring,_,_=rx.read(time.perf_counter())
            if not ring or prev==ring[-1]["frame_id"]:
                time.sleep(.005)
                continue
            f=ring[-1]
            prev=f["frame_id"]
            data=measure.planes(f)
            counts["input"]+=1
            try:r=scan.nominate(data,cam,measure.describe(f)["hw"])
            except measure.NUMERIC:continue
            counts["chart"]+=1
            study(data,cam,r,counts,stats)
    require(not rx.failure and counts["input"]>0,"hardware")
    print("events",dict(counts))
    print("order: same, near, near+filter, near+axes, far, far+axes, unknown")
    for k,v in stats.items():
        print(k,np.round(np.median(v,axis=0),2))
    print("Aggregate only, no images saved.")


if __name__=="__main__":
    run()
