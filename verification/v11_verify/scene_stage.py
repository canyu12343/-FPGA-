"""Isolated E93 build from a receipt-bound E92 physical profile. Never touches JTAG."""
from optical_gate import (ROOT, cp, signature, need, sha, get, stage, timing, Path,
                          argparse, json, re, payload as payload92)
from strip_overlay_v10 import patch, RESERVED
from datetime import datetime
from copy import deepcopy

EPOCH=93
NAME="scene_v11"
RTL=ROOT/"hardware/fpga_core/v11_live"
GATE=RTL/"scene_gate_v11.v"
RANK=RTL/"rank_v11.v"
PDS=stage.PDS
def rebind(base):
    need(base["epoch"]==92 and base["mode"]=="physical" and base["locator"]=="workcell_v10" and
         not base["measurement_verified"],"parent locator")
    s=deepcopy(base)
    build=dict(base["locator_sources"])
    build.update({p.name:stage.fixed(p) for p in (Path(__file__).resolve(),GATE,RANK)})
    digest=signature(json.dumps([NAME,EPOCH,base["profile_sha256"],build],sort_keys=True).encode())
    code=int(digest[:8],16)
    need(code not in RESERVED and code!=base["wire_id"],"wire ID collision")
    s.update(locator=NAME,locator_sources=build,locator_sha256=digest,wire_id=code,internal_id=code,epoch=EPOCH)
    s["generators"].update(build)
    s["camera"].update(cfg_epoch=EPOCH,calib_id=code)
    return s

def payload(d,p):
    raw=bytes.fromhex((d/"src/grid_boot.hex").read_text("ascii"))
    grid=b"".join(raw[i*1034+8:min(i*1034+1032,len(raw)-2)] for i in range(10))
    need(p["epoch"]==EPOCH and p["locator"]==NAME and len(grid)==41*31*8 and
         signature(grid)==p["payload_sha256"] and raw==b"".join(cp.grid_datagrams(grid,EPOCH)),
         "E93 ROM length, identity or CRC")
    return grid

def run_dir(name):
    need(re.fullmatch("scene_[0-9]{8}_[0-9]{6}_[0-9]{6}_s[123]",name),"isolated scene run")
    d=PDS/name
    need(d.resolve()==d,"run path")
    return d

def render(parent,d):
    old=stage.check(parent)
    src=PDS/parent/"src"
    cert=timing(parent)
    prev=get(cert)
    need(old["cell"] and old["epoch"]==92 and prev["run"]==parent and prev["epoch"]==92 and
         prev["pass_internal"] and prev["profile_json"]==stage.fixed(src/"depth_profile.json") and
         prev["sources"]==stage.fixed(src.parent/"optic.json") and
         prev["sha"]==stage.fixed(Path(prev["file"])),"missing routed parent")
    files={k:(src/k).read_bytes() for k in old["files"]}
    need({k:signature(b) for k,b in files.items()}==old["files"],"unverified parent")
    base=json.loads(files["depth_profile.json"])
    p=rebind(base)
    grid=payload92(src.parent,base)
    vh=patch(files["depth_profile.vh"],b"V9_CFG_EPOCH=16'd92;",b"V9_CFG_EPOCH=16'd93;")
    for key in (b"V9_CALIB_ID",b"V9_WIRE_ID"):
        vh=patch(vh,key+b"=32'h%08x;"%base["wire_id"],key+b"=32'h%08x;"%p["wire_id"])
    path=src.as_posix().encode()
    need(vh.count(path)==2,"unexpected memory initialization paths")
    files["depth_profile.vh"]=vh.replace(path,(d/"src").as_posix().encode())
    stream=b"".join(cp.grid_datagrams(grid,EPOCH))
    need(len(stream)==10268,"E93 datagram length")
    files["grid_boot.hex"]="".join("%02x\n"%b for b in stream).encode("ascii")
    p.update(rom_sha256=signature(files["grid_boot.hex"]),files={k:signature(files[k]) for k in
             ("grid_boot.hex","depth_profile.vh","required_rows.hex")})
    files["depth_profile.json"]=(json.dumps(p,indent=2,sort_keys=True,ensure_ascii=True,allow_nan=False)+"\n").encode()
    for oldmod,new,where,inst in (("desk_strip_v10",GATE,"stereo_vision_top.v"," u_strip("),
                                 ("workcell_v10",RANK,"frontier_ccl_v10.v"," cell_rank(")):
        del files[oldmod+".v"]
        files[new.name]=new.read_bytes()
        need(signature(files[new.name])==p["locator_sources"][new.name],"RTL source changed")
        files[where]=patch(files[where],(oldmod+inst).encode(),(new.stem+inst).encode())
    cfg=dict(name=d.name,run_type="staged_scene",parent=parent,receipt=stage.fixed(cert),
             profile=p["profile_sha256"],wire_id=p["wire_id"],overlay=p["locator_sources"],
             cell=True,allow_measurement=False,epoch=EPOCH,files={k:signature(b) for k,b in files.items()})
    return files,cfg

def check(run):
    d=run_dir(run)
    stage.fixed(d/"scene.json")
    cfg=get(d/"scene.json")
    files,expected=render(cfg["parent"],d)
    need(cfg==dict(expected,elab=stage.fixed(d/"elab.log")) and
         cfg["files"]=={p.name:stage.fixed(p) for p in (d/"src").iterdir()},"staged scene changed")
    payload(d,get(d/"src/depth_profile.json"))
    return cfg

def emit(parent,seed):
    name="scene_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+"_s"+str(seed)
    d=run_dir(name)
    files,cfg=render(parent,d)
    src=d/"src"
    src.mkdir(exist_ok=False,parents=True)
    for k,b in files.items():
        with (src/k).open("xb") as f:f.write(b)
    stage.elaborate(d)
    log=(d/"elab.log").read_bytes().decode("utf8","replace")
    need(not re.search(r"(?i)error|unknown module|dangling|expects|pruning|padding|too (many|few)",log),
         "top connections")
    cfg["elab"]=stage.fixed(d/"elab.log")
    cp.save(d/"scene.json",cfg)
    need(check(name)==cfg,"input drift")
    print(name,"STAGED",len(files),"files. Simulation and STA still required.")

if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    group=parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--parent")
    group.add_argument("--check")
    parser.add_argument("--seed",type=int,choices=(1,2,3),default=1)
    a=parser.parse_args()
    if a.check:print("CHECK",check(a.check)["name"])
    else:emit(a.parent,a.seed)
