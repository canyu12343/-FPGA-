"""Rebuild the same-camera E97 project from tracked files, without previous run folders.

Assembly has no camera, network or programmer side effects. The optics,
entry-point, device and receiver format are fixed by the source manifest.
"""
from pathlib import Path
import hashlib,sys,os,json,re,zlib,struct,socket,subprocess,shutil,argparse
from datetime import datetime

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
sys.path[0:0]=[str(ROOT/"software/host_pc"),str(ROOT/"verification/v10_verify")]
from physical_profile_v10 import pack,plan_rows,cp
from geometry_v11 import highlight,turnaround,screen_profile,recovery_profile
from camera_board import STUBS

MANIFEST="7b3ec1302fc5214936c2843b20d8ef9df8e5080c1ee69757ccdce206894dd082"
FOLDER=ROOT/"hardware/pds_board_vga64/contest_v11/same_camera"
PROJECTS=ROOT/".sim_out/pds_v10"
MAC="contest_mac_v9.v"
HEADER="depth_profile.vh"


def check(ok,reason):
    if not ok:raise ValueError(reason)


def read(p):
    check(p.resolve()==p and p.is_file(),"missing or redirected "+p.name)
    return p.read_bytes()


def lf(b):return b.replace(b"\r\n",b"\n")
def sha(b):return hashlib.sha256(b).hexdigest()
def dump(obj):return (json.dumps(obj,sort_keys=True,indent=2,ensure_ascii=True,allow_nan=False)+"\n").encode()


def table():
    raw=lf(read(FOLDER/"assembly.json"))
    check(sha(raw)==MANIFEST,"assembly manifest drift")
    spec=json.loads(raw)
    patch=lf(read(FOLDER/"apply.diff"))
    check(spec["epoch"]==97 and sha(patch)==spec["patch"],"diff drift")
    groups={}
    for part in re.split(r"(?m)^--- ",patch.decode("utf8"))[1:]:
        name,target,body=part.split("\n",2)
        check(name not in groups and target=="+++ "+name,"diff target")
        groups[name]=body
    check(len(spec["files"])==58 and set(groups)=={r["leaf"] for r in spec["files"] if "target" in r},
          "diff coverage")
    return spec,groups


def apply(base,delta):
    """Zero context, exact offsets in both source and result. No external patch tool."""
    source=base.decode("utf8").splitlines(keepends=True)
    pos=0
    out=[]
    for chunk in re.split(r"(?m)^@@ ",delta)[1:]:
        head,*lines=chunk.splitlines(keepends=True)
        match=re.fullmatch(r"-(\d+)(?:,(\d+))? \+(\d+)(?:,(\d+))? @@\n",head)
        check(match is not None,"diff range")
        left,n,right,m=(int(s or 1) for s in match.groups())
        left-=int(n>0)
        right-=int(m>0)
        check(pos<=left<=len(source)-n and len(out)+left-pos==right and len(lines)==n+m,
              "diff length")
        out+=source[pos:left]
        check(lines[:n]==["-"+k for k in source[left:left+n]] and
              all(x.startswith("+") for x in lines[n:]),"old text mismatch")
        out.extend(x[1:] for x in lines[n:])
        pos=left+n
    return "".join(out+source[pos:]).encode("utf8")


def files(spec,changes):
    out={}
    for r in spec["files"]:
        s,n=r["src"],r["leaf"]
        check(project_file(s,n) and n not in out,"non-project source")
        data=lf(read(ROOT/"hardware"/s))
        check(sha(data)==r["sha"],"source drift "+n)
        if n in changes:
            data=apply(data,changes[n])
            check(sha(data)==r["target"],"patch drift "+n)
        # Reconstruct the original bytes even on a checkout with autocrlf.
        e=r["eol"]
        check(e in ("crlf","final_crlf","lf") and data.endswith(b"\n"),"source EOL")
        if e=="crlf":data=data.replace(b"\n",b"\r\n")
        if e=="final_crlf":data=data[:-1]+b"\r\n"
        out[n]=data
    return out


def project_file(s,n):
    return (re.fullmatch(r"(?:fpga_core|fpga_sys|pds_board_vga64)/[a-zA-Z0-9_./]+",s)
            and ".." not in s and re.fullmatch(r"\w+\.(?:v|tcl|fdc)",n))

def resolve(spec):
    f=ROOT/"verification"/spec["sensor"]
    raw=lf(read(f))
    bound=json.loads(read(f.with_name("binding.json")))
    check(sha(raw)==spec["calib"]==bound["files"]["verification/"+spec["sensor"]],"wrong published camera")
    data=json.loads(raw)
    check(data["valid"] is True and data["fit_sha256"]==bound["fit_sha256"]==spec["fit"],"calibration identity")
    # Do not use a saved grid. Reproject as for the original physical build.
    grid,cal=pack(data,f,spec["calib"],{},False)
    record=spec["camera"]
    check(sha(grid)==record["payload_sha256"],"grid differs, check the optics and OpenCV version")
    required,budget=plan_rows(grid,cal["params"])
    check(budget["addressable"] and budget["raw_aw"]==15 and cal["params"]["BUF_ROWS"]==64,
          "outside proven row storage")
    # The original profile ID is the calibration identity for this particular
    # rigid pair. Reconstruct the full wire identity chain from published,
    # non-image hashes, never by reading a previous build or capture.
    hist=[]
    def add(p,epoch,digest):
        code=int(digest[:8],16)
        hist.insert(0,dict(p,epoch=epoch,internal_id=code,wire_id=code,
                         camera=dict(cal["camera"],cfg_epoch=epoch,calib_id=code)))
    for epoch,name in ((92,"workcell_v10"),(93,"scene_v11")):
        src=dict(record["locator_sources"])
        if epoch==92:
            for k in ("rank_v11.v","scene_stage.py","scene_gate_v11.v"):src.pop(k)
        pid=record["profile_sha256"]
        digest=sha(json.dumps([name,epoch,pid,src],sort_keys=True).encode())
        p=dict(params=cal["params"],mode="physical",measurement_verified=False,swap=False,
               profile_sha256=pid,payload_sha256=sha(grid),locator=name,
               locator_sources=src,locator_sha256=digest)
        add(p,epoch,digest)
    for epoch,module,field,option in ((94,highlight,"meter","optical"),
            (95,turnaround,"bus","bus"),(96,screen_profile,"preview","preview"),
            (97,recovery_profile,"resync","resync")):
        src=record[field+"_sources"]
        digest,_=module.key(hist[0],src)
        p=dict(hist[0])
        p.update({option+"_mode":module.VERSION,field+"_sha256":digest,field+"_sources":src})
        add(p,epoch,digest)
    geom=recovery_profile.FrameGeometry(*hist)
    check(geom.wire.calib_id==record["wire_id"] and geom.wire.epoch==97,"epoch")
    return geom,hist,grid,required


def boot(grid,required,profile,src):
    check(src.is_absolute() and src.resolve()==src and src.name=="src","project layout")
    path=src.as_posix()
    check(re.fullmatch("[a-zA-Z0-9 _./:-]+",path),"use a plain ASCII project folder")
    stream=b"".join(cp.grid_datagrams(grid,profile["epoch"]))
    check(len(stream)==10268 and len(required)==480,"ROM lengths")
    fields=("IMG_W","IMG_H","DMAX","FRAC","BUF_ROWS","LOOKAHEAD_Y","LOOKBACK_Y",
            "FB_MM_Q4","FX_INT","FY_INT","CX_INT","CY_INT")
    p=profile["params"]
    check(set(p)==set(fields) and all(isinstance(p[k],int) for k in p),"camera parameters")
    body=["localparam integer V9_%s=%d;"%(k,p[k]) for k in fields]
    body.extend(["localparam [15:0] V9_CFG_EPOCH=16'd97;",
        "localparam [31:0] V9_GRID_CRC32=32'h%08x;"%zlib.crc32(grid),
        "localparam [31:0] V9_CALIB_ID=32'h%08x;"%profile["internal_id"],
        "localparam [31:0] V9_WIRE_ID=32'h%08x;"%profile["wire_id"],
        "localparam integer V9_SWAP=0,V9_BYTES=%d;"%len(stream),
        f'localparam V9_BOOT_PATH="{path}/grid_boot.hex";',
        f'localparam V9_SCAN_PATH="{path}/required_rows.hex";'])
    return {HEADER:("\n".join(body)+"\n").encode("ascii"),
            "grid_boot.hex":"".join("%02x\n"%b for b in stream).encode("ascii"),
            "required_rows.hex":"".join("%03x\n"%y for y in required).encode("ascii")}


def unicast(data,ipv4,dst):
    check(isinstance(dst,bytes) and len(dst)==6 and any(dst) and not dst[0]&1,"unicast NIC needed")
    check(ipv4 in ("192.168.77.1","192.168.137.1"),"unsupported receiver")
    # Keep the board source and OSC9 port fixed. Recompute the IPv4 checksum.
    header=bytes.fromhex("450005bc0000400040110000c0a84d02")+socket.inet_aton(ipv4)
    words=sum(struct.unpack(">10H",header))
    while words>65535:words=(words&65535)+(words>>16)
    ip=header[:10]+struct.pack(">H",65535-words)+header[12:]
    m=b"48'hffffffffffff,"
    p=b"160'h450005bc0000400040112787c0a84d02ffffffff,"
    check(data.count(m)==data.count(p)==1,"MAC template")
    return data.replace(m,b"48'h"+dst.hex().encode()+b",").replace(p,b"160'h"+ip.hex().encode()+b",")


def render(d,ipv4,dst):
    spec,diff=table()
    src=files(spec,diff)
    src[MAC]=unicast(src[MAC],ipv4,dst)
    geom,hist,grid,schedule=resolve(spec)
    src.update(boot(grid,schedule,hist[0],d/"src"))
    check(len(src)==61 and sum(k.endswith(".v") for k in src)==56,"source count")
    bind=dict(run=d.name,mode="same_camera",version=MANIFEST,private=True,epoch=97,profile=hist,
              metric=True,measurement_verified=False,verified_on_board=False,files={k:sha(b) for k,b in src.items()})
    return src,bind,geom,grid


def project(name):
    check(re.fullmatch(r"rebuild_\d{8}_\d{6}_\d{6}_s[123]",name),"build name")
    d=PROJECTS/name
    check(d.resolve()==d,"project path")
    return d


def verify(name,ipv4,dst):
    d=project(name)
    src,expected,geom,grid=render(d,ipv4,dst)
    check(read(d/"assembly.json")==dump(expected),"assembly receipt")
    check({p.name:sha(read(p)) for p in (d/"src").iterdir()}==expected["files"],"staged source difference")
    return expected,geom,grid


def elaborate(d,tool=None):
    program=str(tool or os.environ.get("IVERILOG") or shutil.which("iverilog") or "")
    check(program and Path(program).is_file(),"set IVERILOG to the executable path")
    exe=Path(program).resolve()
    env=dict(os.environ,PATH=os.pathsep.join((str(exe.parent),str(exe.parent.parent/"lib"),os.environ["PATH"])))
    with (d/"stubs.v").open("xb") as f:f.write(STUBS.encode("ascii"))
    with (d/"elab.log").open("xb") as log:
        subprocess.run([exe,"-g2012","-tnull","-I",d/"src","-s","contest_board_v9",
                        d/"stubs.v",*sorted((d/"src").glob("*.v"))],
                      cwd=d,env=env,stdout=log,stderr=subprocess.STDOUT,check=True,timeout=180)
    check(not re.search(b"error|unknown module|dangling|expects|pruning|padding|too (many|few)",
                        read(d/"elab.log"),re.I),"elaboration warnings")
    return sha(read(d/"elab.log"))


def stage(ipv4,dst,seed,tool=None):
    name="rebuild_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+"_s"+str(seed)
    d=project(name)
    src,bind,_,_=render(d,ipv4,dst)
    (d/"src").mkdir(parents=True,exist_ok=False)
    for k,v in src.items():
        with (d/"src"/k).open("xb") as f:f.write(v)
    with (d/"assembly.json").open("xb") as f:f.write(dump(bind))
    elaborate(d,tool)
    verify(name,ipv4,dst)
    return name


def address():
    return os.environ["PG200_LOCAL_IP"],bytes.fromhex(os.environ["PG200_LOCAL_MAC"].replace("-","").replace(":",""))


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
