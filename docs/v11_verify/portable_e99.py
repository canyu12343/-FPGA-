"""Build the E99 metric point-stream variant, keeping the parent assembly immutable."""
import portable_e98 as parent
from portable_e98 import (ROOT,HERE,FOLDER,PROJECTS,MAC,HEADER,MANIFEST,boot,elaborate,address,lf,sha,
                         dump,read,check,datetime,Path,re,argparse,support)
from geometry_v11.quality import cloud_profile as xyz

UNIT="xyz8_v12.v"


def mac_code(src,params):
    def sub(a,b):
        nonlocal src
        check(src.count(a.encode())==1, "E98 MAC assembly changed")
        src=src.replace(a.encode(),b.encode())
    sub("output reg [7:0] address","output wire [7:0] address")
    src=re.sub(rb"\baddress\b",b"body_rd",src)
    sub("output wire [7:0] body_rd","output wire [7:0] address")
    a,h,v,z=params
    sub("    reg [2:0] phase;",f"""    reg [2:0] phase;
    reg [7:0] body_rd;
    wire xyz_rd;
    wire [7:0] xyz_address,xyz_header;
    assign address=xyz_rd ? xyz_address:body_rd;
    xyz8_v12 #(.STEP(22'd{a}),.ORIGIN_X(32'd{h}),
               .ORIGIN_Y(32'd{v}),.F_B(32'd{z})) cloud(
        clk,rst,start,meta[63:48],busy,pos,sample,xyz_rd,xyz_address,xyz_header);""")
    sub("(pos>=82 && !last_packet) ? 8'd0:hdr","(pos>=82 && !last_packet) ? xyz_header:hdr")
    return src


def render(d,ipv4,mac):
    src,prior,_,grid=parent.render(d,ipv4,mac)
    hist=prior["profile"]
    check(UNIT not in src,"cloud source already present")
    src[UNIT]=lf(read(FOLDER.parent/UNIT))
    sources={UNIT:sha(src[UNIT]),"portable_e99.py":sha(lf(read(Path(__file__)))),
             "cloud_profile.py":sha(lf(read(Path(xyz.__file__))))}
    profile=xyz.descriptor(hist[0],sources)
    hist.insert(0,profile)
    geom=xyz.Geometry(*hist)
    src[MAC]=mac_code(src[MAC],profile["projection"])
    required=[int(v,16) for v in src["required_rows.hex"].splitlines()]
    rom=boot(grid,required,profile,d/"src")
    epoch=b"V9_CFG_EPOCH=16'd97;"
    check(rom[HEADER].count(epoch)==1,"unexpected version")
    rom[HEADER]=rom[HEADER].replace(epoch,b"V9_CFG_EPOCH=16'd99;")
    src.update(rom)
    check(len(src)==63 and sum(k.endswith(".v") for k in src)==58,"hardware inventory")
    manifest=dict(prior,mode="same_camera_cloud",epoch=99,profile=hist,files={k:sha(b) for k,b in src.items()})
    return src,manifest,geom,grid


def project(name):
    check(re.fullmatch(r"cloud_\d{8}_\d{6}_\d{6}_s[123]",name),"build name")
    d=PROJECTS/name
    check(d.resolve()==d,"project path")
    return d


def verify(name,ipv4,mac):
    d=project(name)
    src,expected,geom,grid=render(d,ipv4,mac)
    check(read(d/"assembly.json")==dump(expected),"assembly receipt")
    check({p.name:sha(read(p)) for p in (d/"src").iterdir()}==expected["files"],"staged source difference")
    return expected,geom,grid


def stage(ipv4,mac,seed,tool=None):
    name="cloud_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+"_s"+str(seed)
    d=project(name)
    src,bind,_,_=render(d,ipv4,mac)
    (d/"src").mkdir(parents=True,exist_ok=False)
    for k,v in src.items():
        with (d/"src"/k).open("xb") as f:f.write(v)
    with (d/"assembly.json").open("xb") as f:f.write(dump(bind))
    elaborate(d,tool)
    verify(name,ipv4,mac)
    return name


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cmd=cli.add_mutually_exclusive_group(required=True)
    cmd.add_argument("--stage",type=int,choices=(1,2,3))
    cmd.add_argument("--verify")
    a=cli.parse_args()
    if a.stage:print(stage(*address(),a.stage))
    else:
        verify(a.verify,*address())
        print("VERIFIED",a.verify)
