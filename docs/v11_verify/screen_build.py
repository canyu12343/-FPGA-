"""E99 measurement engine, verified MS7210 controller and DDR output registers.

Rebuild only from the immutable cloud source manifest. No external data
goes to a synthesis service. The board credential remains out of the repo.
"""
from pathlib import Path
import argparse, os, re, subprocess
import portable_e99 as parent
from portable_e99 import (MAC, HEADER, HERE, PROJECTS, lf, read, dump, sha,
                          address, datetime, check)
from camera_board import STUBS

MONITOR=parent.FOLDER.parent.parent/"hdmi_probe_v11"
BRIDGE=parent.FOLDER.parent/"display_bridge_v14.v"
TOP="contest_board_v9.v"
PINS="io_v8.fdc"
AUX="ms7210_v8.v"
MODE="screen"
REPLACEMENTS=(
    ("    assign rstn_out=por>=23'd1350000;\n",""),
    ("    ms7210_v8 hd(clk,init_rst,hd_scl,hd_sda,hd_ok,hd_err);",
     """    wire [26:0] video;
    display_bridge_v14 hd(clk,rst,pix,video,hd_scl,hd_sda,rstn_out,
        pix_clk,{r_out,g_out,b_out,de_out,hs_out,vs_out},hd_ok,hd_err);"""),
    ("pix,prst,!key,{r_out,g_out,b_out},de_out,hs_out,vs_out,","pix,prst,!key,video[26:3],video[2],video[1],video[0],"),
    ("    GTP_ODDR_E1 video_clock(.CLK(pix),.D0(1'b0),.D1(1'b1),.CE(1'b1),.RS(1'b0),.Q(pix_clk));\n","")
)


def project(name):
    check(re.fullmatch(r"screen_\d{8}_\d{6}_\d{6}_s[123]",name),"screen run")
    d=PROJECTS/name
    check(d==d.resolve(),"redirected build")
    return d


def modify(files):
    top=lf(files[TOP]).decode("utf8")
    for old,new in REPLACEMENTS:
        check(top.count(old)==1,"board integration drift")
        top=top.replace(old,new)
    text=lf(read(MONITOR/"hdmi_probe_v11.v"))
    check(text.count(b"module probe_pads(")==1,"probe integration")
    pads=text[text.index(b"module probe_pads("):].split(b"endmodule",1)[0]+b"endmodule\n"
    check(b'ODDR_MODE("SAME_EDGE")' in pads,"DDR phase")
    files[TOP]=top.encode("utf8")
    files[AUX]=b"\n".join((lf(read(MONITOR/"probe_bus.v")),pads,lf(read(BRIDGE))))
    return files


def render(d,ipv4,mac,base):
    ref,_,_=parent.verify(base,ipv4,mac)
    a,rec,geom,grid=parent.render(d,ipv4,mac)
    check(rec["profile"]==ref["profile"],"different optical model")
    root=parent.project(base)
    for k,b in a.items():
        adjusted=b.replace((d/"src").as_posix().encode(),(root/"src").as_posix().encode()) if k==HEADER else b
        check(adjusted==read(root/"src"/k),"nonreproducible baseline "+k)
    modify(a)
    hashes={k:sha(b) for k,b in a.items()}
    check({k for k in hashes if hashes[k]!=rec["files"][k]}=={TOP,AUX},"unexpected delta")
    rec=dict(rec,mode="verified_display_bridge",base=base,files=hashes,
             parent_assembly=sha(read(root/"assembly.json")),assembler=sha(lf(read(Path(__file__)))))
    return a,rec,geom,grid


def verify(name,ipv4,mac):
    import json
    d=project(name)
    raw=read(d/"assembly.json")
    _,r,geom,grid=render(d,ipv4,mac,json.loads(raw)["base"])
    check(raw==dump(r) and {p.name:sha(read(p)) for p in (d/"src").iterdir()}==r["files"],"assembly changed")
    return r,geom,grid


def elaborate(d):
    exe=Path(os.environ.get("PG200_OSS","D:/cerc01/oss-cad-suite"))
    env=dict(os.environ,PATH=f"{exe}/bin;{exe}/lib;"+os.environ["PATH"])
    stub=STUBS.replace("module GTP_ODDR_E1(", 'module GTP_ODDR_E1 #(parameter ODDR_MODE="SAME_EDGE")(')
    (d/"stubs.v").write_bytes(stub.encode("ascii"))
    with (d/"elab.log").open("xb") as f:
        subprocess.run([exe/"bin/iverilog.exe","-g2012","-tnull","-I",d/"src","-s",
          "contest_board_v9",d/"stubs.v",*sorted((d/"src").glob("*.v"))],cwd=d,
          env=env,stdout=f,stderr=subprocess.STDOUT,check=True,timeout=360)
    check(not re.search(rb"error|dangling|expects|pruning|padding|too (many|few)|parameter .+ not found",
                        read(d/"elab.log"),re.I),"elaboration")


def stage(base,seed):
    ip,mac=address()
    name="screen_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+"_s"+str(seed)
    d=project(name)
    a,r,_,_=render(d,ip,mac,base)
    (d/"src").mkdir(exist_ok=False,parents=True)
    print(name,flush=True)
    for k,b in a.items():
        with (d/"src"/k).open("xb") as f:f.write(b)
    (d/"assembly.json").write_bytes(dump(r))
    elaborate(d)
    verify(name,ip,mac)
    print("READY",name,flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("run")
    p.add_argument("--stage",type=int,choices=[1,2,3])
    args=p.parse_args()
    if args.stage:stage(args.run,args.stage)
    else:
        verify(args.run,*address())
        print("VERIFIED",args.run)
