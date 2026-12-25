"""Read-only physical scene check. Reports only aggregate counts and medians.

Used to distinguish overexposure, wrong confidence band, truncation, and
whether multiple supported image regions live on the same calibrated plane.
No picture, trace, camera data file or prior box geometry.
"""
import time
from collections import Counter,defaultdict
from dev_pixels import require,cv2,np
from live_binding import current
from geometry_v11 import measure
from geometry_v11.field_lab import panel
from geometry_v11.quality import cloud_input
from geometry_v11.studio import chart_search as survey


def sample(data,cam,seed,stats):
    left,right,q,c=data
    nscene=np.float64(3072.)
    stats["clipped_dark_bright_pct"].append([x/nscene for im in (left,right) for x in
                                            ((im<6).sum(),(im>248).sum())])
    if not seed:return "no_proposal"
    patch=panel.points(data,cam,seed)
    n=patch.normal
    if abs(n[1])>.55 or n[2]<.35:return "not_upright"
    stats["local_n_z"].append([*n,patch.center[2]])
    a,b,d=survey.coeff(cam,n,patch.distance)
    lo,hi=np.percentile(patch.samples[:,:2],[2.,98.],axis=0)
    stats["local_support_wh"].append(hi-lo)
    x,y=np.meshgrid(np.arange(0,640,2),np.arange(0,480,2))
    raw=q[y,x]/64.
    code=c[y,x]
    expected=x*a+y*b+d
    residual=raw-expected
    core=(x>=lo[0])&(x<=hi[0])&(y>=lo[1])&(y<=hi[1])
    inner=core.sum()
    strong=((code&211)==195)&(raw>=2.)&(raw<96.)
    base=((code&18)==2)&(raw>=2.)&(raw<96.)
    mid=((code&210)==194)&(raw>=2.)&(raw<96.)
    for tag,valid in (("q6",base),("filtered",mid),("axes",strong)):
        exact=valid&(abs(residual)<.42)
        nearer=valid&(residual>np.maximum(1.,.083*expected))
        stats[tag+"_support_occluder_pct"].append([100.*v.sum()/inner for v in
            (valid&core,exact&core,nearer&core)])
        for sign in (-1,1):
            if sign==-1:area=(x>lo[0]-30)&(x<lo[0])&(y>=lo[1])&(y<=hi[1])
            else:area=(x>hi[0])&(x<hi[0]+30)&(y>=lo[1])&(y<=hi[1])
            if area.sum():stats[tag+"_side_consistency_nearer_pct"].append([
                100.*v.sum()/area.sum() for v in (valid&area,exact&area,nearer&area)])
        # Remove lines of coincidence: a full-dimensional local majority.
        disk=cv2.boxFilter(exact.astype("f"),-1,(9,9))
        mask=exact&(disk>.20)
        if mask.sum()>40:
            pts=np.column_stack([x[mask],y[mask]])
            extent=np.diff(np.percentile(pts,[1.,99.],axis=0),axis=0)[0]
            stats[tag+"_whole_field_wh"].append(extent)
    return "visible_plane"


def run():
    cv2.setNumThreads(1)
    _,geom,grid=current()
    require(geom.wire.epoch==99,"needs E99")
    cam=measure.camera(geom)
    counters=Counter()
    fields=defaultdict(list)
    prev=None
    with cloud_input.live(geom,grid) as rx:
        end=time.perf_counter()+24.
        while time.perf_counter()<end and sum(counters.values())<74:
            rx.drain()
            _,r,_,_=rx.read(time.perf_counter())
            if not r or prev==r[-1]["frame_id"]:
                time.sleep(.005)
                continue
            f=r[-1]
            prev=f["frame_id"]
            try:counters[sample(measure.planes(f),cam,measure.describe(f)["hw"],fields)]+=1
            except measure.NUMERIC as e:counters[str(e)[:70]]+=1
    require(not rx.failure and len(counters)>0,"no valid stream")
    print("exposures",dict(counters))
    for k,r in fields.items():
        print(k,len(r),np.round(np.median(r,axis=0),3))
    print("PASS read-only aggregate, no images saved")


if __name__=="__main__":
    run()
