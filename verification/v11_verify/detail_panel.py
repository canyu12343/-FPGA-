"""Stage an isolated V17 display experiment from the checked V16 source.

This tool does not call PDS, open a socket, program SRAM, or change any
existing manifest. The original board loader cannot select this experiment.
"""
from pathlib import Path
import argparse
import json
import re
from datetime import datetime
import guard_panel as base
import panel_route_profile as profile
import detail_cells as model
from dev_pixels import require,sha
from panel_compile import PREVIEW
from panel_test import DUT
from screen_build import HEADER

ART=base.ART
CELL="view_cell_v11.v"
SOURCE="guard42_20261223_190630_523766_s1"
DIGEST="d52ba94577226df337d07034cf5bfc739b5cd5d362421c53404687b714c9e9d8"
RECEIPT="detail_scan.json"
ROUTE="detail_route.json"


def unique(source,key,value):
    require(source.count(key)==1,"unknown V16 template")
    return source.replace(key,value)


def view(original):
    code=original.decode("ascii").replace("\r\n","\n")
    reg='    (* syn_ramstyle="block_ram" *) reg [8:0] b0[0:76799],b1[0:76799],b2[0:76799];'
    code=unique(code,reg,'    // Segmented stores, three independent pages.')
    code=unique(code,'    wire [8:0] pair;', '    wire [14:0] pair;')
    code=unique(code,'view_cell_v11 tile(', 'detail_cell_v17 tile(')
    p=code.index("    always @(posedge clk) begin\n        if(tap")
    code=code[:p]+code[code.index("    always @(posedge clk) begin\n        if(rst)",p):]
    a=code.index("    reg [8:0] w0,w1,w2;")
    b=code.index("    reg [3:0] age;",a)
    lut="\n".join(f"                7'd{k}:color_v17=24'h{int(color):06x};"
                  for k,color in enumerate(model.palette()))
    code=code[:a]+"""    wire [14:0] w0,w1,w2;
    detail_store_v17 page0(clk,tap && writer==0,ptr,pair,pix,ra,w0);
    detail_store_v17 page1(clk,tap && writer==1,ptr,pair,pix,ra,w1);
    detail_store_v17 page2(clk,tap && writer==2,ptr,pair,pix,ra,w2);
    (* syn_preserve=1 *) reg [14:0] sample;
    reg [1:0] location;
    always @(posedge pix) begin
        sample<=(reader==0)?w0:(reader==1)?w1:w2;
        location<={y[0],x[0]};
    end
    wire [7:0] shade={2{sample[3:0]}};
    wire [3:0] coverage=sample[7:4];
    function [23:0] color_v17;
        input [6:0] code;
        begin
            case(code)
"""+lut+"""
                default:color_v17=24'h06101a;
            endcase
        end
    endfunction
    wire [23:0] heat=coverage[location]?color_v17(sample[14:8]):24'h06101a;
"""+code[b:]
    code=unique(code,"side ? shade_v16(sample[8:4])","side ? heat")
    code+=("\n"+(ART/"detail_store_v17.v").read_text("ascii"))
    return code.encode("ascii")


def source():
    parent=base.project(SOURCE)
    m=parent/"assembly.json"
    require(m.resolve(strict=True)==m and sha(m)==DIGEST,"other approved source")
    orig=json.loads(m.read_bytes())
    require(base.LAYOUT in orig and orig["epoch"]==99,"expected E99 panel")
    require(profile.confirm(parent)==json.loads((parent/profile.PROOF).read_bytes()),
            "V16 physical profile")
    files={f.name:base.read(f) for f in (parent/"src").iterdir() if f.resolve()==f}
    require({n:base.sha(v) for n,v in files.items()}==orig["files"],"source changed")
    return parent,files,orig


def content(d):
    parent,files,meta=source()
    require(d!=parent and d.name.startswith("guard42_"),"wrong project type")
    files[CELL]=(ART/"detail_cell_v17.v").read_text("ascii").encode("ascii")
    files[PREVIEW]=view(files[PREVIEW])
    files[HEADER]=files[HEADER].replace((parent/"src").as_posix().encode(),(d/"src").as_posix().encode())
    hashed={n:base.sha(blob) for n,blob in files.items()}
    require({k for k in hashed if hashed[k]!=meta["files"][k]}=={HEADER,CELL,PREVIEW},
            "unexpected change outside display and local calibration path")
    info=dict(identifier=d.name,display_version=17,parent=SOURCE,parent_sha256=DIGEST,
              physical=False,files=hashed,builder=sha(Path(__file__)),model=sha(Path(model.__file__)),
              assets={f:sha(ART/f) for f in ("detail_store_v17.v","detail_cell_v17.v")})
    return files,info


def verify(d):
    require(base.project(d.name)==d,"project outside standard directory")
    expected,info=content(d)
    require(base.read(d/"assembly.json")==base.dump(info),"assembly mismatch")
    require({p.name:base.read(p) for p in (d/"src").iterdir()}==expected,"V17 source changed")
    return info


def stage(seed):
    tag=datetime.now().strftime("guard42_%Y%m%d_%H%M%S_%f_s")+str(seed)
    d=base.project(tag)
    print("TRIAL",tag,flush=True)
    files,info=content(d)
    (d/"src").mkdir(parents=True,exist_ok=False)
    for k,v in files.items():
        with (d/"src"/k).open("xb") as f:f.write(v)
    with (d/"assembly.json").open("xb") as f:f.write(base.dump(info))
    base.elaborate(d)
    verify(d)
    print("STAGED",tag,flush=True)


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    q=cli.add_mutually_exclusive_group(required=True)
    q.add_argument("--stage",type=int,choices=(1,2,3))
    q.add_argument("--verify")
    a=cli.parse_args()
    if a.stage:stage(a.stage)
    else:print("VERIFIED",verify(base.project(a.verify))["identifier"])
