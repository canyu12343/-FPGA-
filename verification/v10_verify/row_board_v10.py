"""Staged, non-metric row-alignment experiment. Never impersonate identity or calibration.

Only replace the boot grid and its tag and scheduler envelope. At deployment,
require the parent and the child to pass their *own* physical checks. Neither
the MAC, the pinout nor the release/teammate calibration readers are modified.
"""
import os, re, sys, json, zlib, binascii, struct, contextlib, io
from pathlib import Path
from camera_board import (ROOT,HERE,BASE,path,ARCHIVE,sha,read,encode,patch,digest,need,write,
                          check as parent_check,datetime,elaborate,mac_test,inspect,receiver)
from vertical_probe_v10 import (reg,np,folder,freeze,describe,audit)
from live_rate import BASE as UDP_LOG
import calibration_pack_v9 as cp

def frozen(source,tag):
    need(re.fullmatch(r"row_[a-z0-9_]+",source) and re.fullmatch(r"[0-9a-f]{64}",tag),"evidence")
    f=folder(source)/"summary.json"
    need(sha(f)==tag,"changed observation")
    r=json.loads(f.read_bytes())
    need(not r["metric"] and not r["applied"] and not r["raster_saved"]
         and r["solver"]==sha(Path(reg.__file__)) and r["controller"]==sha(HERE/"vertical_probe_v10.py"),
         "invalid measurement")
    trace=audit(r["session"])
    need(trace["inputs"]==r["receipt"] and trace["source"]=="udp_headless" and not trace["error"],
         "changed stream")
    rows=[json.loads(t) for t in (UDP_LOG/r["session"]/"frames.jsonl").read_bytes().splitlines()]
    ids={(t["frame_id"],t["certificate"]["tick"],t["crc32"]) for t in rows}
    first,later=r["first_records"],r["second_records"]
    all_obs=[(q["frame"],q["tick"],q["crc"]) for q in first+later]
    need(len(set(all_obs))==len(all_obs) and set(all_obs)<=ids and
         all(u[1]<v[1] for u,v in zip(all_obs,all_obs[1:])) and
         min(len(first),len(later))>=15,"insufficient optical samples")
    a=freeze(first)
    stats=describe(later)
    need(a is not None and a.tolist()==r["fixed"] and r["first"]==describe(first)
         and stats==r["second"] and stats["accepted"]>=.8*len(later)
         and stats["residual_px"][2]<min(.55,.5*stats["raw_abs"][2])
         and stats["wrong_sign_px"][2]>stats["raw_abs"][2],"no reliable row model")
    return a

def map_profile(base,d,a):
    coords=reg.nodes(a)
    y,x=np.mgrid[:481:16,:641:16]
    need(coords.shape==(31,41,4) and np.array_equal(coords[:,:,0],x*16) and
         np.array_equal(coords[:,:,1],y*16) and np.array_equal(coords[:,:,2],x*16) and
         np.all(np.diff(coords[:,:,3],axis=0)>0),"only monotone right-row correction is legal")
    shift=coords[:,:,3].astype(int)-y*16
    need(np.max(abs(shift))<=64,"outside envelope")
    # Every interpolated offset is a convex combination of four node
    # offsets rounded to Q4. Include the left eye and both y+1 reads.
    back=max(0,-int(shift.min()//16))
    ahead=max(1,1+int(shift.max()//16))
    need(ahead+back+3<=16,"insufficient line storage")
    blob=coords.tobytes()
    crc=zlib.crc32(blob)
    epoch=2+crc%254
    tag=int(digest(b"OSC9-NONMETRIC-ROW"+blob)[:8],16)
    need(tag not in (0,0x09000001) and crc!=0x435594a2,"reserved grid tag")
    stream=b"".join(cp.grid_datagrams(blob,epoch))
    need(len(stream)==10268,"ROM size")
    text=read(base/"depth_profile.vh")
    for gold,fresh in [
        ("LOOKBACK_Y=0;","LOOKBACK_Y="+str(back)+";"),
        ("LOOKAHEAD_Y=1;","LOOKAHEAD_Y="+str(ahead)+";"),
        ("CFG_EPOCH=16'd1;","CFG_EPOCH=16'd"+str(epoch)+";"),
        ("GRID_CRC32=32'h435594a2;","GRID_CRC32=32'h%08x;"%crc),
        ("CALIB_ID=32'h09000001;","CALIB_ID=32'h%08x;"%tag),
        ((base/"grid_boot.hex").as_posix(),(d/"src/grid_boot.hex").as_posix())]:
        if gold!=fresh:text=patch(text,gold,fresh)
    need("V9_WIRE_ID=32'h00000000;" in text and "V9_SWAP=0" in text,"not a diagnostic camera")
    files={"depth_profile.vh":encode(text),"grid_boot.hex":("".join("%02x\n"%v for v in stream)).encode("ascii")}
    info=dict(coefficients=a.tolist(),epoch=epoch,internal_id=tag,wire_id=0,back=back,ahead=ahead,
              range_q4=[int(shift.min()),int(shift.max())],crc=crc,grid=digest(blob),grid_len=len(blob),
              generator=sha(Path(cp.__file__)),projection=sha(Path(reg.__file__)),metric=False)
    return files,info

def source(d,local,parent,proof,tag):
    p=path(parent)
    need(p!=d and p.resolve()==p,"bad parent")
    r=parent_check(p,local)
    need(r["profile"]=="diagnostic_exposure","source profile")
    a=frozen(proof,tag)
    files={t.name:t.read_bytes() for t in (p/"src").iterdir()}
    new,meta=map_profile(p/"src",d,a)
    need(set(new)<=set(files),"extra build input")
    files.update(new)
    cfg=dict(name=d.name,seed=int(d.name[-1]),parent=parent,parent_manifest=sha(p/"camera.json"),
             evidence=proof,evidence_hash=tag,grid=meta,profile="row_diagnostic",
             inputs={k:digest(b) for k,b in files.items()},controller=sha(Path(__file__)),
             receiver=r["receiver"])
    return cfg,files

def identity(d,local,parent,proof,tag):
    cfg,items=source(d,local,parent,proof,tag)
    need(d.resolve()==d and not (d/"camera.json").exists() and
         set(f.name for f in (d/"src").iterdir())==set(items)
         and all((d/"src"/n).read_bytes()==content for n,content in items.items()),"source drift")
    need(not re.search(r"(?i)error|unknown module|dangling|expects|pruning|padding|too (many|few)",read(d/"elab.log")),
         "elaboration warnings")
    cfg["elab"]=sha(d/"elab.log")
    # This is the unmodified standalone identity-header MAC regression.
    # New epoch and payload are exercised separately, in the row simulation.
    cfg["mac_reference"]=inspect(d,local,receiver(local))
    return cfg

def check(d,local):
    r=json.loads((d/"row.json").read_bytes())
    need(r==identity(d,local,r["parent"],r["evidence"],r["evidence_hash"]),"stale build")
    return r

def create(local,parent,proof,tag,seed):
    need(seed in ("1","2","3"),"seed")
    # The common camera_ prefix is required by the sealed CDC report reader.
    # A row build has only row.json and can never pass the camera.json loader.
    d=path("camera_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+"_s"+seed)
    _,files=source(d,local,parent,proof,tag)
    (d/"src").mkdir(parents=True)
    print(d.name,flush=True)
    for k,v in files.items():write(d/"src"/k,v)
    elaborate(d)
    mac_test(d)
    cfg=identity(d,local,parent,proof,tag)
    write(d/"row.json",encode(json.dumps(cfg,sort_keys=True,indent=2)))
    check(d,local)
    print("ROW NONMETRIC",cfg["grid"]["epoch"],cfg["grid"]["range_q4"],sha(d/"row.json"))

if __name__=="__main__":
    if len(sys.argv)==6:create(*sys.argv[1:])
    elif len(sys.argv)==3:print("VERIFIED",check(path(sys.argv[2]),sys.argv[1])["name"])
    else:raise ValueError("LOCAL PARENT OBS HASH SEED or LOCAL ID")
