"""E99 ray and same-frame audit. Numerical observations only, local."""
import argparse
from collections import Counter
import os
from pathlib import Path
import sys
import time
import zlib
sys.path.insert(0,str(Path(__file__).resolve().parent))
for var in ("OPENBLAS_NUM_THREADS","OMP_NUM_THREADS","MKL_NUM_THREADS"):
    os.environ[var]="1"
from dev_pixels import cv2,RESULTS,stamp,store,sha,ROOT,np,require
import transport_trial as tr
import live_binding as lb
from geometry_v11 import measure
from geometry_v11.quality import cloud_input,cloud_profile as xyz
from geometry_v11.quality import registration
from geometry_v11.studio.stream import Stream,quantiles
from studio_endurance import versions


def version():
    extra=[Path(__file__),*Path(registration.__file__).parent.glob('*.py'),
           *Path(registration.__file__).parent.glob('*.cpp')]
    return dict(versions(),**{k.relative_to(ROOT).as_posix():sha(k) for k in extra})


def projection(frame, q, c, geom):
    """Independent oracle and full-precision ray error for a subsample of analysed frames."""
    buf=frame["xyz8"]
    n=xyz.validate(buf,q,c,geom.wire.constants)
    require(n==frame["xyz_count"],"oracle count")
    p=np.frombuffer(buf,xyz.POINT)
    ok=p["slot"]<192
    if n==0:return 0,None
    pix=xyz.ROWS[ok]//8*192+p["slot"][ok]
    y,x=np.divmod(pix,640)
    cam=geom.cam
    disparity=q[y,x]*(1./64)-cam["d_cx"]
    scale=cam["baseline_mm"]/disparity
    high=((x-cam["cx"])*scale,(y-cam["cy"])*scale,cam["fx"]*scale)
    err=[float(np.max(np.abs(v-p[k][ok]*.25))) for k,v in zip("xyz",high)]
    require(np.isfinite(err).all() and max(err)<.14,"projection bounds")
    return n,err


def face_support(frame,face):
    """Use the projected left ROI, never a 3-D residual cut, to select interior points."""
    vertices=np.asarray(face["corners"],float)
    center=vertices.mean(axis=0)
    normal=np.cross(vertices[1]-vertices[0],vertices[3]-vertices[0])
    size=np.linalg.norm(normal)
    require(np.isfinite(size) and size>1.,"degenerate measured face")
    normal/=size
    roi=np.zeros((480,640),np.uint8)
    corners=np.rint(np.asarray(face["left"])*16).astype("i")
    cv2.fillConvexPoly(roi,corners,1,shift=4)
    roi=cv2.erode(roi,np.ones((17,17),np.uint8))
    a=np.frombuffer(frame["xyz8"],xyz.POINT)
    index=xyz.ROWS//8*192+a["slot"]
    keep=(a["slot"]<192)&(roi.ravel()[index]!=0)
    p=a[keep]
    values=np.stack([p[k] for k in "xyz"],axis=1).astype(float)*.25
    delta=abs((values-center)@normal)
    valid=(p["conf"]&1)!=0
    def describe(x):
        if not len(x):
            return dict(points=0)
        return dict(points=len(x),median=float(np.median(x)),p95=float(np.percentile(x,95)),
                    over10=int(np.sum(x>10.)))
    return dict(full=describe(delta),axes=describe(delta[valid]))


def run(seconds,interface):
    require(5<=seconds<=600, "5..600 s")
    cv2.setNumThreads(1)
    tr.Cable(interface).read()
    binding,geom,grid = lb.current()
    require(isinstance(geom.wire,xyz.CloudWire),"load and certify E99 first")
    stamp0 = version()
    out = RESULTS/("xyz_stream_"+stamp())
    out.mkdir()
    print(out.name,flush=True)
    store(out/"begin.json",dict(source=stamp0,seconds=seconds,hardware=binding))
    counts = Counter()
    events = []
    valid=[]
    errors=[]
    audits=[]
    optics={}
    planes=[]
    def read(gen, ring, meta):
        raw = ring[-1]
        f = meta["frame"]
        require(gen==meta["rx_generation"] and f["id"]==raw["frame_id"] and
                f["crc"]==zlib.crc32(raw["raw"]) and f["epoch"]==99 and
                meta.get("confidence_layout")=="axes_r4_q6_v11","wrong exposure or version")
        counts["analysed"] += 1
        optical=meta.get("optical")
        if optical:
            key=(gen,optical["id"],optical["crc"])
            if key not in optics:
                optics[key]={k:optical[k] for k in ("id","crc","status","features","pairs","cells",
                          "signed_px","median_px","p90_px") if k in optical}
        require(len(raw["xyz8"])==xyz.SIZE and raw["xyz_crc"]==zlib.crc32(raw["xyz8"]),
                "point CRC changed")
        valid.append(raw["xyz_count"])
        if len(valid)%30==1:
            _,_,q,c=measure.planes(raw)
            n,err=projection(raw,q,c,geom)
            counts["oracle"]+=1
            counts["oracle_points"]+=n
            if err is not None:errors.append(err)
            audits.append(dict(fid=f["id"],n=n,crc=raw["xyz_crc"],error_mm=err))
            if meta["tracking"].get("plane"):
                planes.append(dict(fid=f["id"],**face_support(raw,meta["tracking"]["plane"])))
        counts["protocol_ok"] += int(bool(meta["loc_ok"]))
        counts["ccl"] += int(meta["hw"] is not None)
        counts["solid"] += int("box" in meta["solid"])
        if not meta["tracking"].get("plane"):
            return
        counts["patch"] += 1
        require(meta["loc_ok"] and not meta["loc_error"],"chip identity missing")
        if meta["hw"] is None:
            # loc_ok certifies the record, including an empty record.
            counts["face_without_ccl"] += 1
            return
        a = meta["tracking"]["plane"]
        _,_,q,c = measure.planes(raw)
        metrics = registration.compare(meta["cam"],meta["hw"],a,q,c,axial=True)
        counts["inside"] += int(metrics["inside_both"])
        counts["direct"] += int(metrics["direct_q6"] is not None)
        counts["local"] += int(metrics["local_count"]>=8)
        counts["local_consistent"] += int(metrics["local_count"]>=8 and metrics["local_median_px"]<.5)
        counts["coincident"] += int(metrics["inside_both"] and metrics["equivalent_error_px"]<.5)
        events.append(dict(metrics,frame=f,hw=meta["hw"],xyz=a["xyz"],observed=a["observed"],
                           method=meta["tracking"]["mode"],rx_generation=gen))
    with cloud_input.live(geom,grid) as rx:
        with Stream(rx,geom,read,automatic=True,diagnostics=True) as station:
            tic=time.perf_counter()
            check=tic+30.
            while time.perf_counter()-tic < seconds and not rx.closed and not station.fault:
                time.sleep(.05)
                if time.perf_counter()>=check:
                    print("live",len(valid),counts["patch"],sum(valid),flush=True)
                    check+=30.
    current = version()
    meta = station.rates.report()
    require(not station.fault and not rx.failure and meta["valid_interval"] and
            meta["totals"]["analysed"]==counts["analysed"] and stamp0==current and
            counts["analysed"]>0 and
            len(events)+counts["face_without_ccl"]==counts["patch"],"broken interval")
    keys=["iou","signed_to_plane_mm","equivalent_error_px","delta_xyz_mm","chip_uv","face_uv",
          "local_count","local_median_px","observed","xyz"]
    summary={k:quantiles([q[k] for q in events if q[k] is not None]) for k in keys}
    summary["abs_to_plane_mm"]=quantiles([abs(x["signed_to_plane_mm"]) for x in events])
    summary["abs_local_supported_px"]=quantiles([x["local_median_px"] for x in events if x["local_count"]>=8])
    proof=store(out/"observations.json",dict(faces=events,oracle=audits,planes=planes,
                optics=list(optics.values())))
    summary["to_surface_mm"]={}
    for key in ("full","axes"):
        n=sum(v[key]["points"] for v in planes)
        above=sum(v[key].get("over10",0) for v in planes)
        summary["to_surface_mm"][key]=dict(frames=len(planes),points=n,above10=above,
            medians=quantiles([v[key]["median"] for v in planes if v[key]["points"]]),
            p95=quantiles([v[key]["p95"] for v in planes if v[key]["points"]]))
    accepted=[v for v in optics.values() if v["status"]=="sample"]
    summary["vertical"]=dict(samples=len(accepted),observed=len(optics),
        **{k:quantiles([v[k] for v in accepted]) for k in ("signed_px","median_px","p90_px","pairs","cells")})
    summary.update(point_count=quantiles(valid),points=sum(valid),slots=len(valid)*len(xyz.ROWS),
                   max_xyz_diff_mm=quantiles(errors),points_hz=meta["processor_hz"]*float(np.mean(valid)))
    final=dict(summary=summary,station=meta,shapes=station.auto.report(),counts=dict(counts),
               rows_sha=proof,source=current,accuracy_verified=False,stored_images=False,
               paired=True,independent_ground_truth=False)
    print(out.name,store(out/"summary.json",final))
    print("counts",dict(counts))
    print("points/hz",summary["points"],summary["points_hz"],"per frame",summary["point_count"])
    print("rate",meta["hardware_hz"],meta["rx_hz"],meta["totals"])
    for k in ("iou","abs_to_plane_mm","equivalent_error_px","abs_local_supported_px","delta_xyz_mm"):
        print(k,summary[k].get("median"),summary[k].get("p95"))


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--seconds",type=int,default=90)
    parser.add_argument("--interface",type=int,required=True)
    args=parser.parse_args()
    run(args.seconds,args.interface)
