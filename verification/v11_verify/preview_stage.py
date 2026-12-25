"""E96. Keep acquisition, measurement and Ethernet unchanged. Add a qualified HDMI preview."""
from light_stage import (ROOT,PDS,cp,signature,need,sha,get,stage,timing,Path,argparse,json,
                         re,deepcopy,patch,RESERVED,datetime)
from bus_stage import check as parent_check,payload as parent_grid
from geometry_v11.screen_profile import key,VERSION
EPOCH=96
VIDEO=ROOT/"hardware/pds_board_vga64/contest_v11"
BLOCKS=("contest_view_v11.v","view_cell_v11.v","view_badge_v11.v")

def run_dir(name):
    need(re.fullmatch(r"preview_\d{8}_\d{6}_\d{6}_s[123]",name),"bad E96 build")
    out=PDS/name
    need(out.resolve()==out,"redirected path")
    return out


def payload(d,p):
    stream=(d/"src/grid_boot.hex").read_text("ascii")
    raw=bytes.fromhex(stream)
    grid=b"".join(raw[i*1034+8:min(i*1034+1032,len(raw)-2)] for i in range(10))
    need(p["epoch"]==96 and p["preview_mode"]==VERSION and len(grid)==41*31*8 and
         signature(grid)==p["payload_sha256"] and raw==b"".join(cp.grid_datagrams(grid,EPOCH)),
         "E96 grid length or ID")
    return grid


def render(parent,d):
    cfg=parent_check(parent)
    prev=PDS/parent
    src=prev/"src"
    cert=timing(parent)
    report=get(cert)
    need(report["pass_internal"] and report["epoch"]==95 and report["run"]==cfg["name"]==parent
          and report["profile_json"]==stage.fixed(src/"depth_profile.json")
          and report["sources"]==stage.fixed(prev/"bus.json")
          and report["sha"]==stage.fixed(Path(report["file"])),"signed E95 implementation required")
    files={k:(src/k).read_bytes() for k in cfg["files"]}
    need({k:signature(b) for k,b in files.items()}==cfg["files"],"parent source drift")
    base=json.loads(files["depth_profile.json"])
    grid=parent_grid(prev,base)
    p=deepcopy(base)
    path="contest_path_v9.v"
    del files["contest_view_v10.v"]
    for k in BLOCKS:
        need((VIDEO/k).resolve()==VIDEO/k and k not in files,"display path")
        files[k]=(VIDEO/k).read_bytes()
    files[path]=patch(files[path],
        b"contest_view_v10 preview(clk,rst,launch,commit,cancel,v,l,q,published,skipped,",
        b"contest_view_v11 preview(clk,rst,launch,commit,cancel,v,l,q,confidence,certificate[207:32],published,skipped,")
    build={k:signature(files[k]) for k in (path,*BLOCKS)}
    build["preview_stage.py"]=stage.fixed(Path(__file__))
    digest,code=key(base,build)
    need(code not in RESERVED and code!=base["wire_id"],"collision")
    p.update(epoch=EPOCH,preview_mode=VERSION,preview_sources=build,preview_sha256=digest,wire_id=code,internal_id=code)
    p["camera"].update(cfg_epoch=EPOCH,calib_id=code)
    p["generators"].update(build)
    vh=patch(files["depth_profile.vh"],b"V9_CFG_EPOCH=16'd95;",b"V9_CFG_EPOCH=16'd96;")
    for k in (b"V9_CALIB_ID",b"V9_WIRE_ID"):
        vh=patch(vh,k+b"=32'h%08x;"%base["wire_id"],k+b"=32'h%08x;"%code)
    dirname=src.as_posix().encode()
    need(vh.count(dirname)==2,"unexpected ROM roots")
    files["depth_profile.vh"]=vh.replace(dirname,(d/"src").as_posix().encode())
    raw=b"".join(cp.grid_datagrams(grid,EPOCH))
    need(len(raw)==10268,"E96 datagrams")
    files["grid_boot.hex"]="".join("%02x\n"%b for b in raw).encode("ascii")
    p.update(rom_sha256=signature(files["grid_boot.hex"]),files={k:signature(files[k]) for k in
             ("grid_boot.hex","depth_profile.vh","required_rows.hex")})
    files["depth_profile.json"]=(json.dumps(p,indent=2,sort_keys=True,ensure_ascii=True,allow_nan=False)+"\n").encode()
    meta=dict(name=d.name,run_type="staged_preview",parent=parent,receipt=stage.fixed(cert),
              profile=p["profile_sha256"],wire_id=code,overlay=build,cell=True,allow_measurement=False,
              epoch=EPOCH,files={k:signature(b) for k,b in files.items()})
    changed={k for k in files if meta["files"][k]!=cfg["files"].get(k)}
    need(changed=={"depth_profile.json","depth_profile.vh","grid_boot.hex",path,*BLOCKS},"unexpected delta")
    return files,meta

def check(run):
    d=run_dir(run)
    stage.fixed(d/"preview.json")
    cfg=get(d/"preview.json")
    files,expected=render(cfg["parent"],d)
    need(cfg==dict(expected,elab=stage.fixed(d/"elab.log")) and
         cfg["files"]=={p.name:stage.fixed(p) for p in (d/"src").iterdir()},"staged preview changed")
    payload(d,get(d/"src/depth_profile.json"))
    return cfg

def emit(parent,seed):
    name="preview_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+"_s"+str(seed)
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
    cp.save(d/"preview.json",cfg)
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
