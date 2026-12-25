"""Operator-only measured OSC9 collection. No geometry or scoring on held-out parcels.

The operator writes the private partition outside the checkout. Tools in the
checkout only see the public count ledger, never a mixed manifest. A click
authorizes at most one group. There is no continuous recording or auto retry.
"""
from pathlib import Path
from datetime import datetime
from collections import Counter
import math,hashlib,json,os,io,csv,uuid
import hallway_capture as cap
from hallway_replay import recover,indices
from live_binding import current
from dev_pixels import ROOT,RESULTS,stamp,store,sha,require,cv2,np

GOAL={"dev_tune":(4,3,2,1),"blind_eval":(4,4,3,4)}
BANDS=(500,1000,2000,3000)
BOXES=tuple("SMLXYZ")
SURFACE=("印刷纸箱","素色纸箱","纯白盒","薄盒","其他")
LIGHT=("正常","较亮","较暗")
FIELDS=("split","setup","box_id","dist_tier_mm","dist_true_mm","L","W","H","surface_type",
        "light","yaw_note","pitch_deg","camera_height_mm","ground_center_mm","folder","meta_sha256")


def numeric(v,a,b):
    try:x=float(v)
    except (ValueError,TypeError):raise ValueError("请用数字填写厘米数")
    require(math.isfinite(x) and a<=x<=b,"数值超出范围，请检查单位和小数点")
    return x


def label(split,tier,box,dims,h,r,yaw,material,light,scene,pitch):
    require(split in GOAL and tier in BANDS and scene in ("C","N","F","A","B","D"),"选择分组、档位和机位")
    require(box in BOXES and material in SURFACE and light in LIGHT,"选择箱号、材质和光照")
    a,b,c=[round(numeric(x,1,180)*10.,3) for x in dims]
    require(a>=b,"底边长 L 要大于或等于底边宽 W")
    h=numeric(h,3,220)*10.
    r=numeric(r,10,600)*10.
    y=numeric(yaw,-90,90)
    require(y==int(y),"角度请填整数")
    theta=numeric(pitch,-45,85) if pitch.strip() else None
    d=math.hypot(r,h-c/2.)
    lo,hi={500:(300,690),1000:(700,1450),2000:(1500,2520),3000:(2520,3700)}[tier]
    require(lo<=d<=hi,"距离与选择的档位相差过大，请检查尺量和档位")
    return dict(split=split,setup=scene,box_id=box,dist_tier_mm=tier,
                dist_true_mm=round(d,3),distance_measured=True,
                distance_method="floor_tape_hypotenuse",camera_height_mm=round(h,3),
                ground_center_mm=round(r,3),ruler_gt_mm=dict(L=a,W=b,H=c),
                surface_type=material,light=light,yaw_note=int(y),pitch_deg=theta,
                pitch_method="approximate" if theta is not None else "unknown",
                distance_observation="tape via floor projection, not a stereo estimate",
                use="frozen_evaluation_only" if split=="blind_eval" else "development")


def write_once(p,data):
    with p.open("xb") as f:
        f.write(data)
        f.flush()
        os.fsync(f.fileno())
    sig=hashlib.sha256(data).hexdigest()
    require(sig==sha(p),"file verification failed")
    return sig


def derived(frames):
    out={}
    means=[np.rint(np.mean([f[k] for _,f in frames],axis=0,dtype="f")).astype("u1") for k in cap.EYES]
    for name,image in zip(("L_mean8.png","R_mean8.png","preview_sidebyside.png"),
                          [*means,np.hstack(means)],strict=True):
        ok,b=cv2.imencode(".png",image,[cv2.IMWRITE_PNG_COMPRESSION,1])
        require(ok and np.array_equal(cv2.imdecode(b,0),image),"mean encoding")
        out[name]=b.tobytes()
    return out


def save(root,info,frames,stats,counters,geom,cal,binding,maps):
    """Write to a fresh staging folder, check full CRC round trip, then publish."""
    require(root.is_absolute() and root.resolve()==root,"untrusted storage")
    root.mkdir(parents=True,exist_ok=True)
    require(root.resolve()==root,"redirected storage")
    require(len(frames)==8 and all(cap.linked(a,b) for (a,_),(b,_) in zip(frames,frames[1:])),"frame gap")
    require(stats["strict_still"] and stats["issue"] is None,"motion")
    split=info["split"]
    blind=split=="blind_eval"
    require(split in GOAL and (not blind or ROOT not in root.parents),"private storage must be outside the checkout")
    slug=cap.names(info["setup"],info["box_id"],info["dist_tier_mm"],info["yaw_note"])[1]
    token=uuid.uuid4().hex
    name=("sample_"+token if blind else slug+"_"+stamp())
    work=root.parent/("_pending_"+token)
    work.mkdir()
    outputs=cap.encode(frames)
    images={k:write_once(work/k,b) for k,b in outputs.items()}
    extra={}
    for i,(_,f) in enumerate(frames):
        key=f"q6_conf_{i:02d}.bin"
        extra[key]=write_once(work/key,cap.native_planes(f))
    aux=work/"derived"
    aux.mkdir()
    means={k:write_once(aux/k,b) for k,b in derived(frames).items()}
    meta=dict(schema="osc9.field.1",source_mode="osc9",active_sha256=binding,accuracy_verified=False,
              captured_local=datetime.now().astimezone().isoformat(timespec="milliseconds"),
              receiver_sha256=sha(Path(cap.__file__)),operator_sha256=sha(Path(__file__)),
              expected_pair_sha256=cal["fit_sha256"],camera=cap.m.camera(geom),
              native_format="640x480 u16le disp_q, then u8 conf, row-major",
              frame_numbers_verified=True,app_crc_checked=True,swap_lr=False,scene_kind="box",
              width=640,height=480,n_frames=8,source_ids=[a["frame"]["id"] for a,_ in frames],
              split=split,setup=info["setup"],box_id=None if blind else info["box_id"],
              nominal_range_mm=None if blind else info["dist_tier_mm"],
              nominal_yaw_deg=None if blind else info["yaw_note"],quality=stats,counters=counters,
              images=images,native=extra,derived=means,dist_true_mm=None,ruler_gt_mm=None,
              exposures=[dict(frame=a["frame"],rx_generation=a["rx_generation"],skew_lines=a["dt"],
                    age_ms=a["age_ms"],trusted=a["trusted"],invalid=a["invalid"]) for a,_ in frames])
    require(sum(1 for _ in recover(work,meta,maps))==8,"CRC check failed")
    digest=store(work/"meta.json",meta)
    ref=dict(info,folder=name,meta_sha256=digest)
    rs=store(work/"ruler.json",ref)
    csvbuf=io.StringIO(newline="")
    w=csv.DictWriter(csvbuf,fieldnames=FIELDS,extrasaction="ignore")
    w.writeheader();w.writerow(dict(ref,**ref["ruler_gt_mm"]))
    ms=write_once(work/"manifest_summary.csv",csvbuf.getvalue().encode("utf-8-sig"))
    require(sha(work/"meta.json")==digest and sha(work/"ruler.json")==rs,"metadata integrity")
    store(work/"sealed.json",dict(meta=digest,reference=rs,manifest=ms,pairs=8,crc_verified=True))
    require(not (root/name).exists(),"storage collision")
    work.rename(root/name)
    return token


def collect(base,private,info):
    cv2.setNumThreads(1)
    require(base.resolve()==base and base.parent==RESULTS and private.parent not in (ROOT,RESULTS),
            "storage location")
    require(ROOT not in private.parents and private.resolve()==private,"private storage")
    binding=sha(cap.ACTIVE)
    geom,cal=cap.profile()
    _,_,grid=current()
    maps=indices(grid)
    frames,stats,counts=cap.acquire(geom,9.)
    require(sha(cap.ACTIVE)==binding,"changed binding")
    split=info["split"]
    root=(private if split=="blind_eval" else base)/split
    token=save(root,info,frames,stats,counts,geom,cal,binding,maps)
    receipts=base/"counts"
    receipts.mkdir(parents=True,exist_ok=True)
    store(receipts/(token+".json"),dict(split=split,band=info["dist_tier_mm"],pairs=8,verified=True))


def totals(base):
    c=Counter()
    for p in (base/"counts").glob("*.json"):
        v=json.loads(p.read_bytes())
        require(v["split"] in GOAL and v["band"] in BANDS and v["pairs"]==8 and v["verified"] is True,
                "receipt format")
        c[v["split"],v["band"]]+=1
    return c
