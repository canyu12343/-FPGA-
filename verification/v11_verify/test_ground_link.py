"""A software-only source contract plus optional replay through station reconstruction."""
from types import SimpleNamespace
from collections import Counter
import argparse
import zlib
from dev_pixels import cv2,np,require,sha,get
from geometry_v11.studio import ground_link as link,inspection
from geometry_v11 import dashboard
from test_floor_mark import scene
from bench_room import CAM
from udp_contest_v9 import CLOCK


def refuse(fn,reason):
    try:fn()
    except ValueError as exc:
        require(str(exc)==reason,"wrong failure source")
        return 1
    raise AssertionError("accepted "+reason)


def gates():
    # Wrap the 32-bit frame and 64-bit clock simultaneously.
    def exposure(i):
        return dict(frame_id=(2**32-4+i)&0xffffffff,seconds=1.+i/30.,generation=6,
                    certificate=dict(tick=int((2**64-4*int(CLOCK)//30+i*int(CLOCK)//30)%2**64)),
                    cfg_epoch=99,calib_id=1,crc32=i)
    old=exposure(0)
    kept=SimpleNamespace(cam=CAM)
    base=link.Reference.record(kept,old,21)
    for i in (8,35,180,5199,17999):
        require(base.checked(exposure(i),21,CAM) is kept,"discarded sequence")
    bad=0
    e=exposure(28)
    for field in ("cfg_epoch","calib_id","generation"):
        bad+=refuse(lambda:base.checked(dict(e,**{field:1+e[field]}),21,CAM),"reference_profile_changed")
    bad+=refuse(lambda:base.checked(e,20,CAM),"reference_profile_changed")
    bad+=refuse(lambda:base.checked(e,21,dict(CAM,fx=500.)),"reference_profile_changed")
    for packet in (exposure(7),exposure(1),dict(e,crc32=old["crc32"]),exposure(-1)):
        bad+=refuse(lambda:base.checked(packet,21,CAM),"reference_overlap")
    for packet in (dict(e,seconds=e["seconds"]+.7),dict(e,seconds=old["seconds"]),
                   dict(e,certificate=exposure(65)["certificate"]),exposure(18001)):
        bad+=refuse(lambda:base.checked(packet,21,CAM),"reference_time_changed")
    from geometry_v11.quality import floor_mark as mark
    blank,raw,_=scene(0)
    p=mark.point(blank,mark.field_corner.observed(raw),raw)
    frame=dict(disp_q=raw[-1]["disp_q"],conf=raw[-1]["conf"],crc32=16)
    require(link.attach(dict(point=p),frame)["terminal_crc"]==16,"terminal trace")
    for pt in (dict(p,q6=p["q6"]+1),dict(p,frame_index=3)):
        bad+=refuse(lambda:link.attach(dict(point=pt),frame),"reference_endpoint_changed")
    frame["conf"]=frame["conf"].copy()
    x,y=p["uv"]
    frame["conf"][y,x]=18
    bad+=refuse(lambda:link.attach(dict(point=p),frame),"reference_endpoint_changed")
    print("PASS wrap, continuous bursts and",bad,"bad-clock, scope, code or confidence rejections")


def replay():
    import floor_probe
    import ground_history
    import development_bench as db
    path=db.path(ground_history.LOCATION)
    require(sha(path)==ground_history.LOCATION_SHA,"wrong points")
    points=get(path)["rows"]
    tally=Counter()
    for key,frames,cam,bank,prior in floor_probe.inputs():
        fixed=points.pop(key)
        model,evidence=inspection.reconstruct(frames,cam,bank)
        expected={k:v for k,v in fixed.items() if k not in ("sensor_sha256","ms")}
        end=frames[-1]
        packet=link.attach(evidence["ground"],dict(disp_q=end["disp_q"],conf=end["conf"],
                           crc32=zlib.crc32(end.tobytes())))
        require(packet.pop("terminal_crc")==zlib.crc32(end.tobytes()),"wrong final frame")
        require(packet["point"]==expected["point"] and
                packet.get("reason")==expected.get("reason") and
                packet["registered"]==expected["registered"],"changed localization")
        if model:
            require("dims" in prior["combined"] and np.allclose(model["corners"],
                    prior["combined"]["corners"],atol=1.e-4,rtol=0.),"changed main model")
        require(len(dashboard.encode(dict(box=model,evidence=evidence)))<=100000,"metadata budget")
        tally["seen"]+=1
        tally["located"]+=int(packet["accepted"])
        tally["model"]+=int(model is not None)
        if tally["seen"]%5==0:print(dict(tally),flush=True)
    require(not points and tally["seen"]==27 and tally["located"]==14,"coverage")
    print("PASS reference-enabled reconstruction",dict(tally))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--development",action="store_true")
    cv2.setNumThreads(1)
    args=p.parse_args()
    gates()
    if args.development:replay()
