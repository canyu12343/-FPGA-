"""Standalone physical experiment for the PG2L200H video PLL.

Use a small route without any bitstream or cable access to validate the
placement request. Read the real clock sinks, never assume an FDC took effect.
"""
import argparse
import datetime as dt
from pathlib import Path
import hashlib
import json
import re

ROOT=Path(__file__).resolve().parents[2]
WORK=ROOT/".sim_out/v11"
FULL=ROOT/".sim_out/pds_v10"
REF="0c1d96d90411f7a53614c33dbf09ac2432f365bd5e8433f09ba76a74572026e1"
SITE=dict(video="GPLL_7_1381",middle="GPLL_7_1075",network="GPLL_7_769")
CHOICES=("inner","instance","inner_prim","instance_prim","auto")
ROM_NAMES=("panel_map_v16","panel_tiles_v16","panel_digits_v16")


def rom_hints():
    return "".join("define_attribute {v:"+role+"} {syn_romstyle} {logic}\n" for role in ROM_NAMES)


SIMPLE="""// Place-only experiment. No configuration bitstream is generated.
module clk_pair_probe(input clk,output pix_clk,txc,de_out);
    wire pix,tx,locked;
    io_clocks_v8 clocks(clk,pix,tx,locked);
    reg [15:0] addr;
    wire [9:0] m;
    wire [7:0] a;
    wire [3:0] g;
    always @(posedge pix) if(!locked)addr<=0;else addr<=addr+16'd1;
    panel_map_v16 grid(pix,addr[12:0],m);
    panel_tiles_v16 tiles(pix,addr,a);
    panel_digits_v16 digits(pix,addr[12:0],g);
    reg [2:0] accum;
    always @(posedge pix) accum<={^m,^a,^g};
    assign de_out=^accum;
    GTP_ODDR_E1 #(.ODDR_MODE("SAME_EDGE")) clock_pin(
        .CLK(pix),.D0(1'b0),.D1(1'b1),.CE(1'b1),.RS(1'b0),.Q(pix_clk));
    GTP_ODDR_E1 ethclock(.CLK(tx),.D0(1'b1),.D1(1'b0),.CE(1'b1),.RS(1'b0),.Q(txc));
endmodule
"""
TCL="""set src [file dirname [info script]]
create_project clk_pair_probe.pds -project_type rtl -force -syn_tool ads -in_process
set_arch -family Logos2 -device PG2L200H -speedgrade -6 -package FBB676
add_design $src/clk_pair_probe.v
add_design $src/io_clocks_v8.v
add_design $src/panel_hud_v16.v
add_constraint $src/clock.fdc
compile -top_module clk_pair_probe
synthesize -ads
dev_map
place -gplace_seed 1
route
route_optimize
puts "CLOCK_PROBE_COMPLETE"
"""


def check(ok,msg):
    if not ok:raise ValueError(msg)


def digest(data):
    return hashlib.sha256(data).hexdigest()


def locate(kind):
    check(kind in CHOICES,"unknown placement form")
    if kind=="auto":return ""
    extra="/gpll_inst" if kind.startswith("inner") else ""
    pin=":GPLL" if kind.endswith("_prim") else ""
    return "".join("define_attribute {i:clocks/"+role+extra+"} {PAP_LOC} {"+site+pin+"}\n"
                   for role,site in SITE.items())


def clocks(report):
    """Resolve each PLL input and each primary output from PDS's routed report."""
    ins,outs,buf={},{},{}
    for s in report.splitlines():
        r=[v.strip() for v in s.split("|")]
        if len(r)<9:continue
        m=re.fullmatch(r"clocks/(middle|video|network)/gpll_inst",r[1])
        if m and r[3] in ("CLKIN1","CLKOUT0"):
            dest=ins if r[3]=="CLKIN1" else outs
            check(m[1] not in dest,"duplicate PLL entry")
            dest[m[1]]=(r[2],r[4],r[7],r[8])
        if "gopclkbufg" in r[1] and r[4] in ("pix","tx") and r[6]=="CLKOUT0":
            check(r[4] not in buf,"ambiguous global buffer")
            buf[r[4]]=(r[2],r[5],r[7])
    check(set(ins)==set(outs)==set(SITE),"three PLLs required")
    for k,v in ins.items():
        check(v[0]==outs[k][0],"multiple sites")
    check(ins["middle"][1:]==ins["video"][1:]==("nt_clk","clk_ibuf/opit_1","DI_TO_CLK"),
          "both primary PLLs should use D18")
    check(ins["network"][1:]==("clocks/ref40","clocks/middle/gpll_inst","CLKOUT0"),
          "wrong network reference")
    expected={"video":"pix","middle":"clocks/ref40","network":"tx"}
    for k,v in expected.items():check(outs[k][1]==v,"wrong PLL output net "+k)
    for role,signal in (("video","pix"),("network","tx")):
        check(buf[signal][1:]==("clocks/"+role+"/gpll_inst",outs[role][0]),"global clock binding")
    return dict(sites={k:v[0] for k,v in ins.items()},buffers={k:v[0] for k,v in buf.items()})


def ref(d):
    check(re.fullmatch(r"guard(?:30|42)_\d{8}_\d{6}_\d{6}_s[123]",d.name)
          and d.parent==FULL and d.resolve(strict=True)==d,"use a guard reference")
    data=(d/"src/io_clocks_v8.v").read_bytes()
    check(digest(data)==REF,"unexpected PLL equations")
    return data


def source(d,kind):
    original=ref(d)
    constraints=(d/"src/io_v8.fdc").read_text().splitlines()
    selected=[s for s in constraints if s.startswith(("create_clock -name {clk_27m}",
              "create_generated_clock")) or re.match(r"define_attribute \{p:(clk|pix_clk|txc|de_out)\}",s)]
    check(len(selected)==30 and len([s for s in selected if "PAP_IO_LOC" in s])==4,
          "unexpected probe pin constraints")
    fdc="\n".join(selected)+"\n"+rom_hints()+locate(kind)
    return {"io_clocks_v8.v":original,"clk_pair_probe.v":SIMPLE.encode(),
            "panel_hud_v16.v":(d/"src/panel_hud_v16.v").read_bytes(),"clock.fdc":fdc.encode(),"build.tcl":TCL.encode()}


def stage(run,kind):
    files=source(FULL/run,kind)
    d=WORK/("clk_site_"+dt.datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    (d/"src").mkdir(parents=True)
    for k,v in files.items():(d/"src"/k).write_bytes(v)
    (d/"meta.json").write_text(json.dumps(dict(run=run,kind=kind)))
    print(d.name)


def verify(name,routed=False):
    if name.startswith(("guard30_","guard42_")):
        d=FULL/name
        ref(d)
        return clocks((d/"prj_tasks/pnr_1/place_route/contest_board_v9.ror").read_text(errors="replace"))
    check(re.fullmatch(r"clk_site_\d{8}_\d{6}_\d{6}",name),"unknown trial")
    d=WORK/name
    check(d.resolve(strict=True)==d,"redirected path")
    meta=json.loads((d/"meta.json").read_bytes())
    files=source(FULL/meta["run"],meta["kind"])
    check({f.name:f.read_bytes() for f in (d/"src").iterdir()}==files,"probe changed")
    if not routed:return meta
    log=(d/"build.log").read_text(encoding="utf-8",errors="replace")
    check("CLOCK_PROBE_COMPLETE" in log and not re.search(r"^E:",log,re.M),"incomplete route")
    p=d/"prj_tasks/pnr_1/place_route/clk_pair_probe.ror"
    snr=(d/"prj_tasks/syn_1/synthesize/clk_pair_probe.snr").read_text(errors="replace")
    match=re.search(r"Total DRMs\s*=\s*([0-9.]+)",snr)
    check(match and float(match[1])==0.0,"inferred block ROM on logic-only trial")
    observed=clocks(p.read_text(errors="replace"))
    if meta["kind"]!="auto":
        check(observed["sites"]==SITE,"requested placement did not take effect "+str(observed))
    return dict(meta,**observed,report_sha256=digest(p.read_bytes()))


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("run")
    cmd=cli.add_mutually_exclusive_group()
    cmd.add_argument("--stage",choices=CHOICES)
    cmd.add_argument("--routed",action="store_true")
    a=cli.parse_args()
    if a.stage:stage(a.run,a.stage)
    else:print(json.dumps(verify(a.run,a.routed)))
