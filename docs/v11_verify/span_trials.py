"""Three-line validation. Exercises a partial surface, never a cuboid."""
import argparse
from collections import Counter
import time
from dev_pixels import require,cv2,np
from geometry_v11 import measure
from geometry_v11.quality import cloud_input
from geometry_v11.studio import chart_sample as site,chart_search as scan,chart_span as band
from geometry_v11.studio import patch_witness as witness,tracking
from geometry_v11.quality import cloud_profile as xyz


def region(data,cam,seed):
    patch=scan.nominate(data,cam,seed)
    rotation=scan.axes(data,cam,patch)
    guide=band.propose(data,cam,patch,rotation)
    sight=dict(normal=patch.normal.tolist(),distance=float(patch.distance),
               bounds=np.percentile(patch.samples[:,:2],[2.,98.],axis=0).tolist())
    return sight,guide


def sighting(data,cam,wire,target):
    area,guide=target
    patch=site.fit(data,cam,area)
    return band.observe(data,cam,wire,patch,guide)


def fixtures():
    from test_chart import sample
    import upright_contact as contact
    import upright_rig as rig
    for i in range(rig.TOTAL):
        a,b,seed,wire=sample(i)
        yield "flat",i<rig.N,rig.world(i)["mode"],i,a,b,seed,wire
    for i in range(contact.TOTAL):
        plan=contact.plan(i)
        q,c,seed=contact.fixture(plan)
        data=(*contact.render_pair(plan),q,c)
        wire=xyz.reference(q,c,xyz.coefficients(contact.CAM)).tobytes()
        # Occlusion starting at the bottom contact does not invalidate a
        # visible surface location. No part of this fixture measures height.
        yield "desk",i<contact.N or plan["mode"]=="step",plan["mode"],i,data,data,seed,wire


def tests():
    import upright_contact, upright_rig
    counts=Counter()
    failed=Counter()
    bad=[]
    cam=upright_rig.CAM
    for side,positive,mode,index,first,nxt,seed,packet in fixtures():
        counts[side+"_all"]+=positive
        try:
            good=region(first,cam,seed)
            out=sighting(nxt,cam,packet,good)
        except measure.NUMERIC as ex:
            if positive:failed[str(ex)[:46]]+=1
            continue
        if not positive:bad.append((side,index,mode))
        else:
            counts[side]+=1
            point=out["record"]
            x,y=point["uv"]
            if side=="flat":
                scene=upright_rig.world(index)
                z,u,v=upright_rig.face(scene,0,np.array([x,y]))
                require((abs(np.r_[u,v])<=scene["wh"]*.5).all(),"off surface")
            else:
                scene=upright_contact.plan(index)
                _,f,_,_,box,_,opaque=upright_contact.intersections(scene,0)
                require(box[y,x] and not opaque[y,x],"off support")
                z=f[y,x]
            require(abs(point["xyz_mm"][2]/z-1.)<.003,"wrong layer")
            require(out["rim"]["edge"] in ("top","bottom") and
                    not any(k in out for k in ("height","dims","volume","corners")),"partial geometry")
    print("coverage",dict(counts),"failures",dict(failed),"unexpected",bad)
    require(not bad and counts["flat"]>=14 and counts["desk"]>=16,"partial evidence")
    print("PASS partial surface only")


def run(seconds):
    from live_binding import current
    _,geom,grid=current()
    require(geom.wire.epoch==99,"requires real E99")
    cam=measure.camera(geom)
    stats=Counter()
    failures=Counter()
    check=witness.Continuity()
    reference=None
    last=None
    samples=[]
    measured=[]
    with cloud_input.live(geom,grid) as rx:
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            rx.drain()
            gen,ring,_,_=rx.read(time.perf_counter())
            if not ring or last==(gen,ring[-1]["frame_id"]):
                time.sleep(.002)
                continue
            f=ring[-1]
            key=gen,f["frame_id"]
            last=key
            data=measure.planes(f)
            meta=measure.describe(f)
            meta.update(rx_generation=gen)
            frame=meta["frame"]
            stats["frames"]+=1
            cert=f["certificate"]
            if (not meta["hw"] or meta["dark"] or meta["dim"] or abs(meta["dt"])>1. or
                        cert["loc_error"]):
                check.reset()
                stats["skip"]+=1
                continue
            if (not reference or reference[0]!=gen or
                        ((frame["id"]-reference[1])&0xffffffff)>12):
                stats["searches"]+=1
                try:
                    guide=region(data,cam,meta["hw"])
                    reference=gen,frame["id"],guide
                    stats["found"]+=1
                except measure.NUMERIC as ex:
                    reference=None
                    failures["find_"+str(ex)[:50]]+=1
                continue
            mark=None
            start=time.perf_counter()
            try:
                mark=sighting(data,cam,f["xyz8"],reference[2])
                stats["located"]+=1
            except measure.NUMERIC as ex:failures["read_"+str(ex)[:50]]+=1
            samples.append((time.perf_counter()-start)*1000.)
            result=check.update(mark,frame["id"],frame["tick"],tracking.lineage(meta))
            if result:
                stats["confirmed"]+=1
                measured.append(result["record"]["xyz_mm"][2])
    require(not rx.failure and stats["frames"]>0,"no network")
    print("observation",dict(stats))
    print("veto",dict(failures))
    if samples:print("check_ms",np.round(np.percentile(samples,[50,95]),3))
    if measured:print("on_surface_Z_mm",np.round(np.percentile(measured,[5,50,95]),2))
    print("Aggregate only. No pictures, cuboid, or height claim.")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--live",type=int,choices=range(4,91))
    cv2.setNumThreads(1)
    args=p.parse_args()
    if args.live:run(args.live)
    else:tests()
