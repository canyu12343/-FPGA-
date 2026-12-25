"""Build E97 from the checked E96 sources. Preserve the uploaded grid across bad sensor rows."""
from preview_stage import (ROOT,PDS,cp,signature,need,sha,get,stage,timing,Path,argparse,json,VIDEO,
        re,deepcopy,patch,RESERVED,datetime,check as parent_check,payload as parent_grid)
from geometry_v11.recovery_profile import key,VERSION
EPOCH=97
GUARD="pair_cancel_v11.v"
CORE="stereo_vision_top.v"
PATH="contest_path_v9.v"


def run_dir(name):
    need(re.fullmatch(r"resync_\d{8}_\d{6}_\d{6}_s[123]",name),"bad E97 build")
    out=PDS/name
    need(out.resolve()==out,"redirected path")
    return out


def payload(d,p):
    stream=(d/"src/grid_boot.hex").read_text("ascii")
    raw=bytes.fromhex(stream)
    grid=b"".join(raw[i*1034+8:min(i*1034+1032,len(raw)-2)] for i in range(10))
    need(p["epoch"]==97 and p["resync_mode"]==VERSION and len(grid)==41*31*8 and
         signature(grid)==p["payload_sha256"] and raw==b"".join(cp.grid_datagrams(grid,EPOCH)),
         "E97 grid length or ID")
    return grid


def repair(raw):
    # No watchdog retuning. Report the physical abort as a short input, not
    # as a second timeout. The installed calibration RAM is not reset.
    p=b"    input  wire               in_out_ready,"
    raw=patch(raw,p,p+b"\n    input  wire               in_pair_cancel,")
    edge=b"    wire prep_expired ="
    guard=b"""    wire source_discard;
    pair_cancel_v11 u_guard(
        .clk(clk),.rst_n(rst_n),.cancel(in_pair_cancel),
        .writing(cam_open),.waiting(awaiting_rect_sof),.active(frame_admit_busy),
        .flush(wd_flush_pulse),.mask_busy(|wd_lut_mask_cnt),.discard(source_discard));
"""
    raw=patch(raw,edge,guard+edge)
    raw=patch(raw,b"assign frame_ready = grid_descriptor_ok",b"assign frame_ready = !source_discard && grid_descriptor_ok")
    raw=patch(raw,b"wire sof_fire_ok = raw_st_v",b"wire sof_fire_ok = !source_discard && raw_st_v")
    raw=patch(raw,b"wire sof_drop    = raw_st_v",b"wire sof_drop    = !source_discard && raw_st_v")
    raw=patch(raw,b"wire st_in_v     = raw_st_v",b"wire st_in_v     = !source_discard && raw_st_v")
    raw=patch(raw,b"if (frame_admit_busy && all_credits_done && !sof_fire_ok) begin",
                 b"if (frame_admit_busy && all_credits_done && !sof_fire_ok && !source_discard) begin")
    raw=patch(raw,b"end else if (wd_expired && !sof_fire_ok) begin",
                  b"end else if (source_discard || (wd_expired && !sof_fire_ok)) begin")
    raw=patch(raw,b"stat_drop_reason[3] <= 1'b1;",b"if (!source_discard) stat_drop_reason[3] <= 1'b1;")
    return patch(raw,b"if (prep_expired || (in_pix_cnt <",b"if (source_discard || prep_expired || (in_pix_cnt <")


def render(parent,d):
    cfg=parent_check(parent)
    prev=PDS/parent
    src=prev/"src"
    need(cfg["epoch"]==96 and cfg["name"]==parent,"expected E96")
    files={k:(src/k).read_bytes() for k in cfg["files"]}
    need({k:signature(b) for k,b in files.items()}==cfg["files"],"parent source drift")
    base=json.loads(files["depth_profile.json"])
    grid=parent_grid(prev,base)
    p=deepcopy(base)
    need((VIDEO/GUARD).resolve()==VIDEO/GUARD and GUARD not in files,"guard")
    files[GUARD]=(VIDEO/GUARD).read_bytes()
    files[CORE]=repair(files[CORE])
    files[PATH]=patch(files[PATH],b".in_out_ready(1'b1),",b".in_out_ready(1'b1),.in_pair_cancel(cancel),")
    build={k:signature(files[k]) for k in (CORE,GUARD,PATH)}
    build["resync_stage.py"]=stage.fixed(Path(__file__))
    digest,code=key(base,build)
    need(code not in RESERVED and code!=base["wire_id"],"collision")
    p.update(epoch=EPOCH,resync_mode=VERSION,resync_sources=build,resync_sha256=digest,wire_id=code,internal_id=code)
    p["camera"].update(cfg_epoch=EPOCH,calib_id=code)
    p["generators"].update(build)
    vh=patch(files["depth_profile.vh"],b"V9_CFG_EPOCH=16'd96;",b"V9_CFG_EPOCH=16'd97;")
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
    meta=dict(name=d.name,run_type="staged_resync",parent=parent,receipt=stage.fixed(prev/"preview.json"),
              profile=p["profile_sha256"],wire_id=code,overlay=build,cell=True,allow_measurement=False,
              epoch=EPOCH,files={k:signature(b) for k,b in files.items()})
    changed={k for k in files if meta["files"][k]!=cfg["files"].get(k)}
    need(changed=={"depth_profile.json","depth_profile.vh","grid_boot.hex",CORE,PATH,GUARD},"unexpected delta")
    return files,meta


def check(run):
    d=run_dir(run)
    stage.fixed(d/"resync.json")
    cfg=get(d/"resync.json")
    files,expected=render(cfg["parent"],d)
    need(cfg==dict(expected,elab=stage.fixed(d/"elab.log")) and
         cfg["files"]=={p.name:stage.fixed(p) for p in (d/"src").iterdir()},"staged resync changed")
    payload(d,get(d/"src/depth_profile.json"))
    return cfg

def emit(parent,seed):
    name="resync_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+"_s"+str(seed)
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
    cp.save(d/"resync.json",cfg)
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
