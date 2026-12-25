"""Local OSC9 camera image. Bound to a verified direct board and the filmed desk port.
All generated files, including private addresses, stay in the ignored PDS tree.
"""
from direct_board import check as old_check,ARCHIVE,ROOT,BASE,OSS,HERE,need,encode,read,write,patch,digest,sha,Path,sys
from direct_board import mac_test,inspect,receiver,datetime,re,os,subprocess,json
from camera_overlay import overlay
from test_camera_v10 import ANCHOR,SRC,verify
import shutil

def path(name):
    need(re.fullmatch(r"camera_\d{8}_\d{6}_\d{6}_s[123]",name),"id")
    return BASE/name

def source(d,local,proof):
    meta=old_check(BASE/ANCHOR,local)
    src=SRC
    old=json.loads(read(ARCHIVE/"timing"/(ANCHOR+".json")))
    need(old["pass_internal"] and old["private"] and not old["metric"] and
        old["sources"]==sha(BASE/ANCHOR/"direct.json") and
        old["sha"]==sha(Path(old["file"]))=="f77fe056bb45c95227f3a94839d1d5c9ff33849998fcc00466e9d1439dc51d19",
        "invalid reference receiver")
    files={p.name:p.read_bytes() for p in src.iterdir()}
    files.update(overlay(src))
    files["depth_profile.vh"]=encode(patch(read(src/"depth_profile.vh"),(src/"grid_boot.hex").as_posix(),
        (d/"src/grid_boot.hex").as_posix()))
    bind=dict(name=d.name,anchor=ANCHOR,anchor_manifest=old["sources"],controller=sha(Path(__file__)),
          seed=int(d.name[-1]),profile="diagnostic_exposure",proof=verify(proof),
          inputs={k:digest(b) for k,b in files.items()},receiver=meta["private_receiver"])
    return bind,files

# For connectivity only. The real clocks are qualified by PDS on the unchanged PLLs/FDC.
STUBS="""module GTP_ODDR_E1(input CLK,CE,RS,D0,D1,output Q);endmodule
module GTP_GPLL #(parameter CLKIN_FREQ=0,STATIC_RATIOI=1,STATIC_RATIOM=1,
 STATIC_RATIOF=1,STATIC_DUTYF=1,STATIC_RATIO0=1,STATIC_DUTY0=1)
 (input CLKIN1,RST,CLKIN_SEL,CLKIN2,CLKFB,PLL_PWD,CLKOUT0_SYN,DPS_CLK,DPS_EN,
 DPS_DIR,APB_CLK,APB_RST_N,APB_SEL,APB_EN,APB_WRITE,input[4:0] APB_ADDR,
 input[15:0] APB_WDATA,output CLKOUT0,LOCK);endmodule
"""
def elaborate(d):
    write(d/"stubs.v",encode(STUBS))
    env=dict(os.environ,PATH=os.pathsep.join((str(OSS),str(OSS.parent/"lib"),os.environ["PATH"])))
    with (d/"elab.log").open("xb") as out:
        cmd=[OSS/"iverilog.exe","-g2012","-tnull","-I",d/"src","-s","contest_board_v9",d/"stubs.v",
             *sorted((d/"src").glob("*.v"))]
        subprocess.run(cmd,cwd=d,env=env,stdout=out,stderr=subprocess.STDOUT,check=True,timeout=180)
def identity(d,local,proof):
    r,files=source(d,local,proof)
    need(d.resolve()==d and {p.name for p in (d/"src").iterdir()}==set(files) and
         all((d/"src"/k).read_bytes()==b for k,b in files.items()),"drift")
    elab=read(d/"elab.log")
    need(not re.search(r"(?i)error|unknown module|dangling|expects|pruning|padding|too (many|few)",elab),
         "elaboration warnings")
    r["elab"]=sha(d/"elab.log")
    r["mac"]=inspect(d,local,receiver(local))
    return r

def check(d,local):
    obj=json.loads(read(d/"camera.json"))
    need(obj==identity(d,local,obj["proof"]["name"]),"invalid camera evidence")
    return obj

def create(local,proof,seed):
    need(seed in ("1","2","3"),"seed")
    d=path("camera_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+"_s"+seed)
    _,items=source(d,local,proof)
    (d/"src").mkdir(parents=True)
    print(d.name,flush=True)
    for k,b in items.items():write(d/"src"/k,b)
    elaborate(d)
    mac_test(d)
    info=identity(d,local,proof)
    write(d/"camera.json",encode(json.dumps(info,sort_keys=True,indent=2)))
    check(d,local)
    print("PASS",info["mac"]["packets"],info["proof"],sha(d/"camera.json"))

if __name__=="__main__":
    if len(sys.argv)==4:create(*sys.argv[1:])
    elif len(sys.argv)==3:print("VERIFIED",check(path(sys.argv[2]),sys.argv[1])["name"])
    else:raise ValueError("use LOCAL_ADDRESS PROOF SEED or LOCAL_ADDRESS RUN")

