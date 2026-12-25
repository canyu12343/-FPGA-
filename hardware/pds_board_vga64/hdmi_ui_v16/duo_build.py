"""Build the direct RGB viewfinder from the verified standalone pin/clock design."""
import argparse
import datetime as dt
import hashlib
import json
from pathlib import Path
import re
import sys

from duo_art import tables
from panel_art import ROOT,colors

HERE=Path(__file__).resolve().parent
LITE=HERE.parent/"hdmi_live_v15"
sys.path.insert(0,str(LITE))
import audit_live as base
from audit_live import require,sha

HOME=ROOT/".sim_out/v11"
PAIR=r"hdmi_pair_\d{8}_\d{6}_\d{6}"
TOP="hdmi_live_v15.v"
EYE="live_eye_v15.v"
SCAN="live_scan.v"


def run_dir(name,pattern=PAIR):
    require(re.fullmatch(pattern,name) is not None,"invalid run identifier")
    d=(HOME/name).resolve(strict=True)
    require(d.parent==HOME and d.name==name and (d/"src").resolve(strict=True)==d/"src",
            "unexpected directory")
    return d


def replace(s,a,b,n=1):
    require(s.count(a)==n,"source contract: "+str(a))
    return s.replace(a,b)


def high_rate(files):
    """Only change sensor timing. Use the exact ROM validated on the 42 Hz measurement board."""
    fname="ov5640_init_rom_v4.v"
    sensor=files[fname].replace(b"\r\n",b"\n")
    for old,new in (("303646","303662"),("3A0217","3A0203"),("3A0310","3A03D4"),
                    ("3A0927","3A099E"),("3A0A00","3A0A01"),("3A0BF6","3A0B59"),
                    ("3A0E03","3A0E02"),("3A0D04","3A0D02"),("3A1417","3A1403"),("3A1510","3A15D4")):
        sensor=replace(sensor,("24'h"+old+";").encode(),("24'h"+new+";").encode())
    require(hashlib.sha256(sensor).hexdigest()==
            "708578323966ae680cdfc9a9b117f847a965f55caa6357276d43b05a0c4e1318",
            "42 Hz ROM differs from on-board trial")
    files[fname]=sensor
    files["probe.fdc"]=replace(files["probe.fdc"],b"-period {17.857}",b"-period {12.755}",2)


def sources(parent,d,fps):
    src=run_dir(parent,base.RUN)/"src"
    base.check_sources(src)
    files={p.name:p.read_bytes() for p in src.iterdir() if p.is_file()}
    require(len(files)==12 and len([f for f in files if f.endswith(".v")])==10,"unexpected sources")
    top=(src/TOP).read_text()
    top=replace(top,"wire [7:0] l,r;","wire [15:0] l,r;")
    top=replace(top,"read_addr,l,r,ll,rl,pixels);","read_addr,l,r,ll,rl,lt,rt,pixels);")
    files[TOP]=top.encode()
    eye=(src/EYE).read_text()
    eye=replace(eye,"output reg [7:0] sample","output reg [15:0] sample")
    eye=eye[:eye.index("    reg [7:0] b0[")]+eye[eye.index("    reg v1,h1,"):]
    eye=eye[:eye.index("    wire [7:0] r=")]+eye[eye.index("    wire write="):]
    before=eye.index("    always @(posedge pclk) begin\n        if(write")
    after=eye.index("    always @(posedge pclk) begin\n        if(sr[2])")
    ports="""    wire [15:0] q0,q1,q2;
    duo_store b0(pclk,write && wr==0,addr,{hi,din},pix,read_addr,q0);
    duo_store b1(pclk,write && wr==1,addr,{hi,din},pix,read_addr,q1);
    duo_store b2(pclk,write && wr==2,addr,{hi,din},pix,read_addr,q2);
"""
    eye=eye[:before]+ports+eye[after:]
    eye=eye[:eye.index("    reg [7:0] q0,q1,q2;")]+"    always @(posedge pix) begin\n"+eye[eye.index("        sample<=rd==0"):]
    files[EYE]=eye.encode()+(HERE/"duo_store.v").read_bytes()
    scan=(HERE/"duo_scan.v.in").read_text(encoding="ascii")
    pal="\n".join(f"                8'd{i}: swatch=24'h{value:06x};"
                  for i,value in enumerate(colors()[:160]))
    scan=replace(scan,"@PALETTE@",pal)
    scan=replace(scan,"@ROM@",(d/"src").as_posix(),3)
    control=(src/SCAN).read_text()
    scan+="\n"+control[control.index("// Only the volatile"):]
    files[SCAN]=scan.encode("ascii")
    rom,n=tables()
    files.update(rom)
    require(fps in (30,42),"invalid source rate")
    if fps==42:
        high_rate(files)
    return files,n


def manifest(parent,files,n,fps):
    return dict(parent=parent,tiles=n,format="RGB565",version=3,sensor_hz=fps,
                sha256={k:hashlib.sha256(v).hexdigest() for k,v in sorted(files.items())})


def stage(parent,fps):
    d=HOME/("hdmi_pair_"+dt.datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    files,n=sources(parent,d,fps)
    (d/"src").mkdir(parents=True)
    for name,data in files.items():
        (d/"src"/name).write_bytes(data)
    (d/"sources.json").write_text(json.dumps(manifest(parent,files,n,fps),indent=2))
    validate(d.name)
    print("STAGED",d.name,n,"tiles",fps,"Hz")


def validate(name):
    d=run_dir(name)
    row=json.loads((d/"sources.json").read_text())
    fps=row["sensor_hz"]
    files,n=sources(row["parent"],d,fps)
    require(row==manifest(row["parent"],files,n,fps),"build recipe changed")
    require(set(files)=={p.name for p in (d/"src").iterdir()},"unexpected source files")
    for file,data in files.items():
        require((d/"src"/file).read_bytes()==data,"stale source "+file)
    return d


TESTS=["duo_store.v","tb_duo_store.sv","duo_test.py","tb_duo.sv","duo_reference.cpp","duo_preview.py","panel_preview.py",
       "duo_art.py","panel_art.py","duo_scan.v.in","duo_build.py"]


def proof(d):
    files=[HERE/f for f in TESTS]+[LITE/f for f in ("tb_live_eye.sv","tb_live_io.sv","audit_live.py","test_live.py","live_rx.py")]
    return dict(run=d.name,source_digest=sha(d/"sources.json"),
                tests={f.name:sha(f) for f in files},passed=True)


def verified(name):
    d=validate(name)
    require(json.loads((d/"simulation.json").read_text())==proof(d),"missing or stale test results")
    return d


def audit(name):
    d=verified(name)
    log=(d/"build.log").read_text(encoding="utf-8",errors="replace")
    require(not re.search(r"DRC-20(?:18|64)|(?i:cannot (?:open|read).*duo.*hex)",log),"route issue")
    sensor=json.loads((d/"sources.json").read_text())["sensor_hz"]
    rates=base.RATES if sensor==30 else dict(base.RATES,cam1_pclk=78.4,cam2_pclk=78.4)
    result=base.check_route(d,rates)
    report=(d/"prj_tasks/pnr_1/place_route/hdmi_live_v15.ror").read_text(errors="replace")
    def total(label,count):
        rows=[r.split("|") for r in report.splitlines() if r.startswith("|")]
        data=[int(row[2]) for row in rows if len(row)>3 and row[1].strip()==label]
        require(len(data)==count,"resource report coverage "+label)
        return sum(data)
    usage=dict(lut=total("+ LUT",2),lutm=total("+ LUT as Memory",1),ff=total("+ FF",2),
               drm_grid=total("DRM(grid)",1),apm=total("+ APM",1))
    require(usage["lut"]<=119850 and usage["lutm"]==0 and usage["drm_grid"]<=332,"resource gate")
    result["usage"]=usage
    require(re.search(r"gopclkbufg.*\|\s*pix\s*\|\s*video/gpll_inst\s*\|\s*CLKOUT0\s*\|\s*GPLL_7_1381\s*\|",
                      report),"unexpected video PLL placement")
    result["video_pll"]="GPLL_7_1381"
    result["sensor_hz"]=sensor
    routed=Path(result["file"])
    inputs=[*list((d/"src").iterdir()),d/"simulation.json",d/"sources.json"]
    require(max(f.stat().st_mtime_ns for f in inputs)<routed.stat().st_mtime_ns,"rebuild required")
    result.update(view="direct_dual_rgb565",simulation_sha256=sha(d/"simulation.json"))
    return result


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action",choices=("stage","checked","audit"))
    parser.add_argument("run")
    parser.add_argument("--fps",type=int,choices=(30,42),default=30)
    args=parser.parse_args()
    if args.action=="stage":
        stage(args.run,args.fps)
    elif args.action=="checked":
        print(verified(args.run))
    else:
        print(json.dumps(audit(args.run),indent=2))
