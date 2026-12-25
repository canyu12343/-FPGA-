"""Live E99 instrument. Discard all pixels. Report only aggregate geometry and transfer checks."""
import time
from collections import Counter,defaultdict
from dev_pixels import require,np,cv2
from live_binding import current
from geometry_v11 import measure,visible
from geometry_v11.field_lab import panel
from geometry_v11.quality import cloud_input
from geometry_v11.studio import cargo_points


def inspect(f,cam,stats):
    data=measure.planes(f)
    left,right,q,c=data
    meta=measure.describe(f)
    seen=meta["hw"]
    group=cargo_points.group(f["xyz8"],cam)
    stats["brightness"].append([float(left.mean()),float(right.mean()),float(left.std()),float(right.std())])
    stats["reliable_cells"].append([group["reliable"],group["cells"]])
    if not seen:return "no_hw"
    stats["ccl_bounds_z"].append([seen[k] for k in ("x0","y0","x1","y1","z_mm")])
    patch=panel.points(data,cam,seen)
    stats["plane"].append([*patch.normal,patch.center[2],patch.error,len(patch.samples)])
    rot=panel.orient(data,cam,patch)
    xy=patch.xy@rot
    lo,hi=np.percentile(xy,[.8,99.2],axis=0)
    offsets=[]
    for a,s in [(0,-1),(0,1),(1,-1),(1,1)]:
        hit=panel.scan(data,cam,patch,rot,lo,hi,a,s,18.)
        offsets.append(hit)
    lines,angles,weights,scores=np.asarray(offsets).T
    l,r,t,b=lines
    stats["inside_shift_px"].append((np.array([lo[0],hi[0],lo[1],hi[1]])-lines)*[-1,1,-1,1])
    stats["contrast"].append(scores)
    stats["slope"].append(angles)
    dist=np.max((xy[:,[0,0,1,1]]-lines)*[-1,1,-1,1],axis=1)
    stats["coplanar_beyond"].append([float((dist>k).mean()) for k in (0.,2.5,6.,10.,18.)])
    plane=np.array([[l,t],[r,t],[r,b],[l,b]])
    points=patch.center+patch.scale*plane@(patch.basis@rot).T
    boundary=visible.exterior(dict(n=patch.normal,corners=points,offset=patch.distance,
         sig=patch.error,scale=patch.scale),cam,q,c)
    for k in ("continues","inside","farther"):
        stats["boundary_"+k].append([v[k] for v in boundary])
    panel.observe(data,cam,seen)
    return "visible"


def run():
    cv2.setNumThreads(1)
    _,geom,grid=current()
    require(geom.wire.epoch==99 and cargo_points.connect(),"installed E99")
    cam=measure.camera(geom)
    stats=defaultdict(list)
    causes=Counter()
    first=None
    last=None
    with cloud_input.live(geom,grid) as rx:
        start=time.perf_counter()
        while time.perf_counter()-start<18 and sum(causes.values())<32:
            rx.drain()
            _,ring,_,_=rx.read(time.perf_counter())
            if not ring or ring[-1]["frame_id"]==last:
                time.sleep(.004)
                continue
            f=ring[-1]
            last=f["frame_id"]
            if first is None:first=last
            try:causes[inspect(f,cam,stats)]+=1
            except measure.NUMERIC as exc:causes[str(exc)[:56]]+=1
            time.sleep(.035)
    require(not rx.failure and len(causes)>0,"no usable frames")
    print("camera",first,last,"causes",dict(causes))
    for key,values in stats.items():
        print(key,len(values),np.round(np.median(values,axis=0),4))
    print("aggregate only, no acquisition saved")


if __name__=="__main__":
    run()
