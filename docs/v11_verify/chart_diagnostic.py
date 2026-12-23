"""Bounded, aggregate-only physical test of the proposal and current-frame gates.

The same measured plane is checked against the original simpler nearer-layer
test and the support-aware test. Never print/persist an image or open an
archive. Aggregate acquisition reasons and same-frame vetoes independently.
"""
import argparse
from collections import Counter
import time
from dev_pixels import cv2,np,require
from live_binding import current
from geometry_v11 import measure
from geometry_v11.quality import cloud_input
from geometry_v11.studio import chart_sample, chart_search, chart_contact, chart_refresh, tracking
from geometry_v11.studio import patch_witness as witness
from geometry_v11.studio.stream import quantiles
from test_chart_contact import abrupt


def attempt(data,cam,region,wire,stats):
    patch=chart_sample.fit(data,cam,region)
    ref,lo,hi,inv,corr=witness.stereo(data,cam,patch)
    problems={}
    for name,func,args in (
        ("before",abrupt,(data,lo,hi,inv)),
        ("contact",chart_contact.layer_test,(data,lo,hi,inv)),
        ("sides",chart_contact.flanks,(data,ref,lo,hi,inv)),
        ("sample",witness.choose,(data,cam,wire,patch.center,lo,hi,inv))):
        try:func(*args)
        except measure.NUMERIC as exc:
            problems[name]=str(exc)[:60]
    stats["patch_tested"]+=1
    for key in problems:stats[key+"_"+problems[key]]+=1
    for name in ("before","contact"):
        if not any(k in problems for k in (name,"sides","sample")):stats[name+"_point"]+=1


def run(seconds):
    cv2.setNumThreads(1)
    _,geom,grid=current()
    require(geom.wire.epoch==99,"needs E99")
    cam=measure.camera(geom)
    frames=Counter()
    stats=Counter()
    failure=Counter()
    boxes=[]
    patches=[]
    target=None
    previous=None
    with cloud_input.live(geom,grid) as rx:
        deadline=time.monotonic()+seconds
        while time.monotonic()<deadline:
            rx.drain()
            gen,ring,_,_=rx.read(time.perf_counter())
            if not ring:
                time.sleep(.006)
                target=previous=None
                continue
            f=ring[-1]
            frame=f["frame_id"]
            if (gen,frame)==previous:
                time.sleep(.001)
                continue
            previous=gen,frame
            data=measure.planes(f)
            marker=measure.describe(f)["hw"]
            frames["exposures"]+=1
            if not marker:continue
            frames["seeds"]+=1
            if not target or target[0]!=gen or ((frame-target[1])&0xffffffff)>9:
                fresh=chart_search.hypothesis(data,cam,marker)
                stats["hypotheses"]+=1
                failure.update(fresh["reasons"].values())
                target=None
                if fresh.get("site") or fresh.get("plane"):
                    target=gen,frame,fresh
                    if fresh.get("site"):
                        s=fresh["site"]
                        w,h=np.diff(s["bounds"],axis=0)[0]
                        patches.append([w,h,s["distance"]])
                    if fresh.get("plane"):
                        b=fresh["plane"]
                        boxes.append([*b["observed"],b["xyz"][2]])
                continue
            ref=target[2]
            if ref.get("plane"):
                frames["face_tests"]+=1
                try:
                    measured=chart_refresh.refit(data,cam,ref["plane"],marker)
                    if tracking.agree(measured,ref["plane"]):
                        frames["face_recovered"]+=1
                        poly=np.asarray(measured["left"])
                        norm=np.asarray(measured["normal"])
                        eq=chart_search.coeff(cam,norm,norm@measured["xyz"])
                        chart_contact.layer_test(data,poly.min(0),poly.max(0),eq)
                        frames["contact_pass"]+=1
                except measure.NUMERIC as ex:frames["face_"+str(ex)[:40]]+=1
            if not ref.get("site"):continue
            site=ref["site"]
            frames["site_tests"]+=1
            (x,y),(X,Y)=site["bounds"]
            if max(x,marker["x0"])>=min(X,marker["x1"]) or max(y,marker["y0"])>=min(Y,marker["y1"]):
                frames["other_component"]+=1
            try:attempt(data,cam,site,f["xyz8"],stats)
            except measure.NUMERIC as exc:frames["site_"+str(exc)[:40]]+=1
    require(not rx.failure and frames["exposures"]>0,"no live")
    print("observations",dict(frames))
    print("search",dict(failure))
    print("trials",dict(stats))
    for name,r in (("regions_px_plane_distance_mm",patches),("hypotheses_W_H_Z_mm",boxes)):
        print(name,len(r),{k:np.round(v,2).tolist() for k,v in quantiles(r).items() if k in ("p05","median","p95")})
    print("No images saved, no geometry released.")


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--seconds",type=int,choices=range(1,91),default=15)
    run(**vars(parser.parse_args()))
