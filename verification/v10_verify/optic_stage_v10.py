"""Isolated camera top for a verified 640x480 optical profile.

No JTAG or network I/O. The simulation-only branch never writes a project
recipe and expires with its temporary directory. The real branch requires a
bound calibration, parent image and audited source hashes. It cannot activate
the receiver or mark a physical measurement verified.
"""
from physical_profile_v10 import (ROOT,BASE,OUT,cp,Path,load,fixed,signature,render,verify,
    resolve,need,np,json,sys,re,EPOCH)
from camera_board import elaborate
from datetime import datetime
from tempfile import TemporaryDirectory
from contextlib import redirect_stdout
from io import StringIO
import argparse
import strip_overlay_v10 as strip_hw
import workcell_overlay_v10 as cell_hw
REFERENCE="camera_20261221_202023_220700_s1"
SIMROOT=ROOT/".sim_out/v10"
PDS=ROOT/".sim_out/pds_v10"
SCHEDULE=ROOT/"hardware/pds_board_vga64/contest_v10/optic_schedule_v10.v"
HERE=Path(__file__).resolve().parent
def previous():
    d=PDS/REFERENCE
    t=OUT/"timing"/(REFERENCE+".json")
    fixed(t);cert=load(t)
    need(cert["run"]==REFERENCE and cert["epoch"]==89 and cert["metric"] is False
         and cert["mode"]=="component_diagnostic" and cert["pass_internal"] and
         cert["sources"]==fixed(d/"component.json") and cert["sha"]==fixed(Path(cert["file"])),
         "parent image receipt")
    cfg=load(d/"component.json")
    need(cfg["name"]==REFERENCE and cfg["period_tx"]==2464 and cfg["high"]==6 and
         cfg["grid"]["wire_id"]==0 and not cfg["grid"]["metric"],"paced VGA reference required")
    src=d/"src"
    need({p.name for p in src.iterdir()}==set(cfg["inputs"]),"parent files")
    files={k:(src/k).read_bytes() for k in cfg["inputs"]}
    need({k:signature(b) for k,b in files.items()}==cfg["inputs"] and
         all((src/k).resolve()==(src/k) for k in files),"changed reference source")
    return files,dict(image=REFERENCE,proof=fixed(t),bitstream=cert["sha"],inputs=cert["sources"])
def make(folder,grid,prop,test=False,strip=False,cell=False):
    need(not (cell and strip),"multiple locators")
    files,parent=previous()
    need(folder.resolve()==folder and folder.name=="src" and folder.parent.parent in (SIMROOT,PDS),"staging path")
    if test:
        need(folder.parent.parent==SIMROOT and prop['proof']['kind']=='test',"synthetic test boundary")
        del files["build.tcl"]
        del files["io_v8.fdc"]
    else:
        need(folder.parent.parent==PDS and prop['proof']['kind'] in ('ipad','teammate'),"physical source required")
        grid2,receipt=verify(BASE/prop["profile_sha256"])
        need(grid2==grid and all(receipt[k]==v for k,v in prop.items()),"profile receipt")
    rom=render(folder,grid,prop)
    if cell:rom,prop=cell_hw.install(files,rom,grid,prop)
    elif strip:rom,prop=strip_hw.install(files,rom,grid,prop)
    files.update(rom)
    top=files["stereo_vision_top.v"]
    needle=b"remap_scheduler_v6 #("
    need(top.count(needle)==1 and top.count(b".cfg_lookahead_y(12'd0)")==1,"incompatible core")
    files["stereo_vision_top.v"]=top.replace(needle,b"optic_schedule_v10 #(")
    files[SCHEDULE.name]=SCHEDULE.read_bytes()
    layout=files["contest_path_v9.v"]
    for piece in [b"V9_SWAP ? b:a",b".CAL_ID(V9_WIRE_ID)",b".GRID_CRC32_V9(V9_GRID_CRC32)",
                  b".FB_Q6(V9_FB_MM_Q4)",b".LOOKBACK_Y(V9_LOOKBACK_Y)",b".FB_MM_Q4(V9_FB_MM_Q4)",
                  b".GRID_ID_V9(V9_CALIB_ID)",b".GRID_EPOCH_V9(V9_CFG_EPOCH)",b".EPOCH(V9_CFG_EPOCH)",
                  b"RAW_AW=(V9_LOOKAHEAD_Y<=6) ? 14 : ((V9_LOOKAHEAD_Y<=26) ? 15:16)"]:
        need(piece in layout,"profile signal missing")
    need(b".CALIBRATED(V9_WIRE_ID!=0)" in layout and b".AW(5)" in layout,"queue")
    cfg=dict(name=folder.parent.name,derived_from=parent,profile=prop["profile_sha256"],
          run_type="compile_test" if test else "staged_optical",allow_measurement=False,
          strip=strip,cell=cell,epoch=prop["epoch"],wire_id=prop["wire_id"],overlay=prop.get("locator_sources",{}),
          scheduler=fixed(SCHEDULE),controller=fixed(Path(__file__)),
          files={k:signature(b) for k,b in files.items()})
    return files,cfg
def emit(d,grid,prop,test=False,strip=False,cell=False):
    src=d/"src"
    src.mkdir(exist_ok=False,parents=True)
    files,cfg=make(src,grid,prop,test,strip,cell)
    for k,b in files.items():
        with (src/k).open("xb") as f:f.write(b)
    elaborate(d)
    log=(d/"elab.log").read_bytes().decode("utf8","replace")
    need(not re.search(r"(?i)error|unknown module|dangling|expects|pruning|padding|too (many|few)",log),
        "top connections")
    cfg['elab']=fixed(d/"elab.log")
    cp.save(d/"optic.json",cfg)
    need(cfg["files"]=={p.name:fixed(p) for p in src.iterdir()},"staging changed")
    return cfg
def self_test(strip=False,cell=False):
    from test_physical_profile_v10 import example,fixture
    with TemporaryDirectory(dir=SIMROOT,prefix="optic_compile_") as tmp:
        d=Path(tmp).resolve()
        grid,prop=fixture(example()[-1])
        cfg=emit(d,grid,prop,True,strip,cell)
        need(not (d/"src/build.tcl").exists() and not cfg["allow_measurement"],"test mode")
        print("PASS analytical camera top, paired LUT, full VGA core, D1, MAC, HDMI, compile only",len(cfg["files"]),"epoch",cfg["epoch"])
def source(tag):
    need(re.fullmatch("[0-9a-f]{64}",tag),"profile name")
    grid,receipt=verify(BASE/tag)
    p=receipt["proof"]
    grid2,prop=resolve(p["kind"],p["key"],Path(p["audit"]) if p.get("audit") else None)
    need(grid==grid2 and prop["profile_sha256"]==tag,"unstable calibration")
    return grid,prop
def check(k):
    need(re.fullmatch("optical_[0-9]{8}_[0-9]{6}_[0-9]{6}_s[123]",k),"isolated run")
    d=PDS/k
    need(d.resolve()==d,"source path")
    v=load(d/"optic.json")
    files,cfg=make(d/"src",*source(v["profile"]),strip=v["strip"],cell=v["cell"])
    need(cfg["files"]=={p.name:fixed(p) for p in (d/"src").iterdir()} and
        v==dict(cfg,elab=fixed(d/"elab.log")),"preflight mismatch")
    return v
if __name__=="__main__":
    arg=argparse.ArgumentParser(description=__doc__)
    modes=arg.add_mutually_exclusive_group(required=True)
    modes.add_argument('--test',action='store_true')
    modes.add_argument('--check')
    modes.add_argument('--profile')
    only=arg.add_mutually_exclusive_group()
    only.add_argument('--cell',action='store_true',help='E92 complete foreground inside the two strips')
    only.add_argument('--strip',action='store_true',help='E91 locator, different on-wire ID')
    arg.add_argument('--seed',type=int,choices=(1,2,3),default=1)
    a=arg.parse_args()
    need(not (a.check and (a.strip or a.cell)),"check takes the locator from the manifest")
    if a.test:self_test(a.strip,a.cell)
    elif a.check:print("CHECK",check(a.check)["name"])
    else:
        grid,prop=source(a.profile)
        s="optical_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+"_s"+str(a.seed)
        spec=emit(PDS/s,grid,prop,strip=a.strip,cell=a.cell)
        need(check(s)==spec,"input drift")
        print(s,"STAGED only. Physical test and STA still required.")
