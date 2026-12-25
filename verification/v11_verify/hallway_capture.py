"""Operator-triggered, local-only OSC9 field groups on the verified receiver.

No automatic capture. One explicit command saves at most eight pairs, with
optional original Q6/confidence planes and no labels passed to inference. The portable team's OSV8
directory and the held-out partition are never used here.
"""
import argparse
import hashlib
import re
from collections import deque,Counter
from datetime import datetime
from check_live_alignment import profile,receive,HTTPConnection,cv2,np,m,time,json,Path,require
from dev_pixels import RESULTS,stamp,store,sha
from geometry_v11 import burst
from live_binding import ACTIVE

EYES=("raw_left","raw_right")
N=8


def linked(a,b):
    left,right=a["frame"],b["frame"]
    return (a["rx_generation"]==b["rx_generation"] and
            all(left[k]==right[k] for k in ("generation","epoch","cal")) and
            (right["id"]-left["id"])%(1<<32)==1 and
            675000<=(int(right["tick"])-int(left["tick"]))%(1<<64)<=1215000)


def assess(frames):
    require(len(frames)==N,"eight exposures")
    pairs=[tuple(f[k].copy() for k in EYES) for _,f in frames]
    motion=max(float(cv2.absdiff(x,y).mean())
               for pair in pairs[1:] for x,y in zip(pairs[0],pair))
    local=float(burst.check(pairs))
    means=[[float(x.mean()) for x in pair] for pair in pairs]
    clip=max(float((x>=250).mean()) for pair in pairs for x in pair)
    issue=("not_static" if motion>2.5 else
           "lighting" if clip>.15 or not 18<=np.min(means)<=np.max(means)<=235 else
           "sync" if max(abs(meta["dt"]) for meta,_ in frames)>2 else None)
    return dict(motion_diff=motion,local_change=local,strict_still=local<=1.,
                mean_gray=means,clip_fraction_max=clip,issue=issue)


def acquire(geom,seconds):
    key=""
    win=deque(maxlen=N)
    counts=Counter()
    h=HTTPConnection("127.0.0.1",18613,timeout=1.5)
    end=time.monotonic()+seconds
    try:
        while time.monotonic()<end:
            try:meta,f=receive(h,geom,key,duration=min(2.,end-time.monotonic()))
            except TimeoutError:
                counts["timeout"]+=1
                continue
            key=meta["key"]
            counts["received"]+=1
            if not 0<=meta["age_ms"]<=150:
                counts["old"]+=1
                win.clear()
                continue
            if win and not linked(win[-1][0],meta):
                counts["gap"]+=1
                win.clear()
            win.append((meta,f))
            if len(win)<N:continue
            stats=assess(win)
            if stats["issue"] is None:
                if not stats["strict_still"]:
                    counts["local_motion"]+=1
                    continue
                return list(win),stats,dict(counts)
            counts[stats["issue"]]+=1
    finally:h.close()
    raise ValueError("no group saved "+str(dict(counts)))


def names(scene,box,tier,yaw):
    require(bool(re.fullmatch("[a-zA-Z][a-zA-Z0-9_-]{0,31}",scene)),"setup name")
    if box=="empty":
        require(tier==0 and yaw is None,"no target for empty_ref")
        return "empty_ref",scene+"_empty"
    require(box in ("S","M","L","X","Y","Z") and tier in (500,1000,2000,3000) and
            yaw is not None and -90<=yaw<=90,"specify box, nominal range and orientation")
    return "dev_tune",f"{scene}_{box}_{tier}_{yaw:+03d}"


def encode(frames):
    output={}
    for i,(_,f) in enumerate(frames):
        for key,letter in zip(EYES,"LR"):
            image=f[key]
            require(image.shape==(480,640) and image.dtype==np.uint8,"bad camera image")
            ok,png=cv2.imencode(".png",image,[cv2.IMWRITE_PNG_COMPRESSION,1])
            require(ok and np.array_equal(cv2.imdecode(png,cv2.IMREAD_UNCHANGED),image),
                    "lossless encode")
            output[f"{letter}_{i:02d}.png"]=png.tobytes()
    require(len(output)==2*N,"incomplete group")
    return output

def native_planes(frame):
    q,conf=frame["disp_q"],frame["conf"]
    require(q.shape==conf.shape==(480,640) and q.dtype==np.dtype("<u2") and
            conf.dtype==np.uint8,"native plane shape")
    return q.tobytes(order="C")+conf.tobytes(order="C")


def run(session,scene,box,tier,yaw,save,seconds,native=False,*,before_save=None):
    require(bool(re.fullmatch(r"hallway_\d{8}_\d{6}",session)),"local session")
    require(1<=seconds<=20,"bounded attempt")
    split,slug=names(scene,box,tier,yaw)
    root=RESULTS/session/split
    require(root.resolve()==root and not root.is_symlink(),"local storage only")
    cv2.setNumThreads(1)
    binding=sha(ACTIVE)
    geom,cal=profile()
    frames,stats,counters=acquire(geom,seconds)
    captured=datetime.now().astimezone().isoformat(timespec="milliseconds")
    require(all(linked(a,b) for (a,_),(b,_) in zip(frames,frames[1:])),"noncontiguous")
    ids=[a["frame"]["id"] for a,_ in frames]
    brief=dict(ids=ids,counters=counters,quality=stats,saved_pairs=0)
    if not save:return brief
    if before_save is not None:
        require(box=="empty" and before_save([f for _,f in frames],m.camera(geom)) is True,
                "reference check failed, no group saved")
    require(binding==sha(ACTIVE),"binding changed")
    images=encode(frames)
    group=root/(slug+"_"+stamp())
    group.mkdir(exist_ok=False,parents=True)
    hashes={}
    for name,raw in images.items():
        path=group/name
        with path.open("xb") as h:h.write(raw)
        hashes[name]=hashlib.sha256(raw).hexdigest()
        require(sha(path)==hashes[name],"disk verification")
    extra={}
    if native:
        for i,(_,f) in enumerate(frames):
            name=f"q6_conf_{i:02d}.bin"
            data=native_planes(f)
            with (group/name).open("xb") as h:h.write(data)
            extra[name]=hashlib.sha256(data).hexdigest()
            require(sha(group/name)==extra[name],"Q6 disk verification")
    meta=dict(native=extra,native_format="640x480 u16le disp_q, then u8 conf, row-major" if native else None,
              schema="osc9.field.1",split=split,setup=scene,source_mode="osc9",
              captured_local=captured,active_sha256=binding,receiver_sha256=sha(Path(__file__)),
              expected_pair_sha256=cal["fit_sha256"],camera=m.camera(geom),
              app_crc_checked=True,swap_lr=False,frame_numbers_verified=True,
              width=640,height=480,n_frames=N,source_ids=ids,images=hashes,
              quality=stats,counters=counters,
              exposures=[dict(frame=a["frame"],rx_generation=a["rx_generation"],
                 skew_lines=a["dt"],age_ms=a["age_ms"],trusted=a["trusted"],invalid=a["invalid"])
                 for a,_ in frames],
              scene_kind="empty_support" if split=="empty_ref" else "box",
              box_id=None if split=="empty_ref" else box,
              nominal_range_mm=tier or None,nominal_yaw_deg=yaw,
              dist_true_mm=None,ruler_gt_mm=None,accuracy_verified=False)
    digest=store(group/"meta.json",meta)
    require(sha(group/"meta.json")==digest,"metadata verification")
    brief.update(saved_pairs=N,native_sets=len(extra),path=str(group),digest=digest)
    print(json.dumps(brief,ensure_ascii=False),flush=True)
    if box!="empty":
        from geometry_v11 import precision_view
        try:
            require(precision_view.attach(),"native kernels unavailable")
            result=precision_view.solve(m.planes(frames[-1][1]),m.camera(geom))
            fit=result["box"]
            print("last_frame_only",json.dumps({k:fit[k] for k in ("dims","rig_range_mm")}))
        except m.NUMERIC as exc:
            print("last_frame_rejected",str(exc)[:96])
    return None


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session")
    parser.add_argument("scene")
    parser.add_argument("box",choices=("empty","S","M","L"))
    parser.add_argument("--tier",type=int,default=0)
    parser.add_argument("--yaw",type=int)
    parser.add_argument("--seconds",type=float,default=10.)
    parser.add_argument("--save",action="store_true",help="explicit operator confirmation required")
    parser.add_argument("--native",action="store_true",help="include the corresponding FPGA Q6 and confidence planes")
    result=run(**vars(parser.parse_args()))
    if result:print(json.dumps(result,ensure_ascii=False))
