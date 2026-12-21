"""E94 adds a dual-eye highlight detector. All CSI/DVP, SGM and packet logic stays bound."""
from scene_stage import (ROOT,PDS,RTL,cp,signature,need,sha,get,stage,timing,Path,argparse,json,
                         re,deepcopy,patch,RESERVED,datetime,check as parent_check,payload as parent_grid)
from geometry_v11.highlight import key,VERSION
EPOCH=94
MONITOR=RTL/"highlight_v11.v"


def upgrade_meter(raw):
    old=b"wire bright=clip_l>=N/8 || clip_r>=N/8 || sum_l>=N*164 || sum_r>=N*164;"
    new=b"""wire flat_area;
    highlight_v11 local_meter(clk,rst || launch || cancel,fire && collecting,eol,roi,l,r,flat_area);
    // Two independent thresholds. Keep one full 1.5x rise between local
    // dimming and the global dark threshold. Never request EV on one eye.
    wire flat_bright=flat_area && sum_l>=N*90 && sum_r>=N*90;
    wire bright=clip_l>=N/8 || clip_r>=N/8 || sum_l>=N*164 || sum_r>=N*164 || flat_bright;"""
    return patch(raw,old,new)


def run_dir(name):
    need(re.fullmatch(r"light_\d{8}_\d{6}_\d{6}_s[123]",name),"bad E94 build")
    out=PDS/name
    need(out.resolve()==out,"redirected path")
    return out


def payload(d,p):
    stream=(d/"src/grid_boot.hex").read_text("ascii")
    raw=bytes.fromhex(stream)
    grid=b"".join(raw[i*1034+8:min(i*1034+1032,len(raw)-2)] for i in range(10))
    need(p["epoch"]==94 and p["optical_mode"]==VERSION and len(grid)==41*31*8 and
         signature(grid)==p["payload_sha256"] and raw==b"".join(cp.grid_datagrams(grid,EPOCH)),
         "E94 grid length or ID")
    return grid


def render(parent,d):
    cfg=parent_check(parent)
    prev=PDS/parent
    src=prev/"src"
    cert=timing(parent)
    report=get(cert)
    need(report["pass_internal"] and report["epoch"]==93 and report["run"]==cfg["name"]==parent
          and report["profile_json"]==stage.fixed(src/"depth_profile.json")
          and report["sources"]==stage.fixed(prev/"scene.json")
          and report["sha"]==stage.fixed(Path(report["file"])),"signed E93 implementation required")
    files={k:(src/k).read_bytes() for k in cfg["files"]}
    need({k:signature(b) for k,b in files.items()}==cfg["files"],"parent source drift")
    base=json.loads(files["depth_profile.json"])
    grid=parent_grid(prev,base)
    p=deepcopy(base)
    files[MONITOR.name]=MONITOR.read_bytes()
    path="contest_path_v9.v"
    files[path]=upgrade_meter(files[path])
    build={k:signature(files[k]) for k in (path,MONITOR.name)}
    build["light_stage.py"]=stage.fixed(Path(__file__))
    digest,code=key(base,build)
    need(code not in RESERVED and code!=base["wire_id"],"collision")
    p.update(epoch=EPOCH,optical_mode=VERSION,meter_sources=build,meter_sha256=digest,wire_id=code,internal_id=code)
    p["camera"].update(cfg_epoch=EPOCH,calib_id=code)
    p["generators"].update(build)
    vh=patch(files["depth_profile.vh"],b"V9_CFG_EPOCH=16'd93;",b"V9_CFG_EPOCH=16'd94;")
    for k in (b"V9_CALIB_ID",b"V9_WIRE_ID"):
        vh=patch(vh,k+b"=32'h%08x;"%base["wire_id"],k+b"=32'h%08x;"%code)
    dirname=src.as_posix().encode()
    need(vh.count(dirname)==2,"unexpected ROM roots")
    files["depth_profile.vh"]=vh.replace(dirname,(d/"src").as_posix().encode())
    raw=b"".join(cp.grid_datagrams(grid,EPOCH))
    need(len(raw)==10268,"E94 datagrams")
    files["grid_boot.hex"]="".join("%02x\n"%b for b in raw).encode("ascii")
    p.update(rom_sha256=signature(files["grid_boot.hex"]),files={k:signature(files[k]) for k in
             ("grid_boot.hex","depth_profile.vh","required_rows.hex")})
    files["depth_profile.json"]=(json.dumps(p,indent=2,sort_keys=True,ensure_ascii=True,allow_nan=False)+"\n").encode()
    meta=dict(name=d.name,run_type="staged_light",parent=parent,receipt=stage.fixed(cert),
              profile=p["profile_sha256"],wire_id=code,overlay=build,cell=True,allow_measurement=False,
              epoch=EPOCH,files={k:signature(b) for k,b in files.items()})
    changed={k for k in files if meta["files"][k]!=cfg["files"].get(k)}
    need(changed=={"depth_profile.json","depth_profile.vh","grid_boot.hex",MONITOR.name,path},"unexpected delta")
    return files,meta

def check(run):
    d=run_dir(run)
    stage.fixed(d/"light.json")
    cfg=get(d/"light.json")
    files,expected=render(cfg["parent"],d)
    need(cfg==dict(expected,elab=stage.fixed(d/"elab.log")) and
         cfg["files"]=={p.name:stage.fixed(p) for p in (d/"src").iterdir()},"staged light changed")
    payload(d,get(d/"src/depth_profile.json"))
    return cfg

def emit(parent,seed):
    name="light_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+"_s"+str(seed)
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
    cp.save(d/"light.json",cfg)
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
