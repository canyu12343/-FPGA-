"""Private SRAM-only diagnostic profile. The local receiver address stays in .sim_out.

Anchor the stream contents to the completed V10 board simulation. Compare the
changed MAC and its reference pin-for-pin, then verify actual bytes in Python.
The PHY is covered separately by test_phy_guard.
"""
from lab_wire import BASE,ROOT,OSS,REF,HERE,read,write,sha,need,encode,ip,patch,digest
from board_stage import receipt
from test_phy_guard import PHY,proof
from datetime import datetime
from pathlib import Path
import os,sys,re,json,struct,subprocess,zlib
BOARD="board_20261221_113919_423_s1"
STREAM="stream_20261221_115530_521610"
ARCHIVE=ROOT/"board_test_kit/results_v10"
TB=HERE/"tb_direct_mac_v10.sv"

def path(name):
    need(re.fullmatch(r"direct_\d{8}_\d{6}_\d{6}_s[123]",name),"identifier")
    return BASE/name

def receiver(local):
    dst=bytes.fromhex(os.environ["PG200_LOCAL_MAC"].replace("-",""))
    need(local in ("192.168.77.1","192.168.137.1") and len(dst)==6 and any(dst) and
         not dst[0]&1,"verify receiver")
    return dst

def stream():
    s=BASE/BOARD
    f=ARCHIVE/(STREAM+".json")
    lock=ROOT/".sim_out/v10"/STREAM/"hashes.json"
    need(sha(s/"source.json")=="3b6556c65df43f0d6018b06f16f40163cb6eb149b233aefff719b4716d0cb9b9" and
         sha(f)=="13b7b2150c3d39016b252344bb498c3cc419783c7132836b2425879949f9bac2","different reference")
    r=json.loads(read(f))
    need(r['board']==BOARD and r['passed'] and r['manifest']==sha(lock),"missing stream replay")
    m=receipt(s)
    need(m["proof"]["id"]=="board_io_20261221_113755_193","different cycle proof")
    return dict(board=BOARD,source=sha(s/"source.json"),stream=sha(f),inputs=sha(lock))

def files(d,dst,local):
    f=BASE/BOARD/"src"
    items={p.name:p.read_bytes() for p in f.iterdir()}
    need(len(items)==52 and items["contest_mac_v9.v"]==(REF/"src/contest_mac_v9.v").read_bytes() and
         items["phy_v8.v"]==(REF/"src/phy_v8.v").read_bytes(),"different board files")
    items["phy_v8.v"]=PHY.read_bytes()
    items["build.tcl"]=(REF/"src/build.tcl").read_bytes()
    mac=read(f/"contest_mac_v9.v")
    mac=patch(mac,"48'hffffffffffff,","48'h"+dst.hex()+",")
    mac=patch(mac,"160'h450005bc0000400040112787c0a84d02ffffffff,","160'h"+ip(local).hex()+",")
    items["contest_mac_v9.v"]=encode(mac)
    items["depth_profile.vh"]=encode(patch(read(f/"depth_profile.vh"),(f/"grid_boot.hex").as_posix(),
                                           (d/"src/grid_boot.hex").as_posix()))
    return items

def mac_test(d):
    gold=read(REF/"src/contest_mac_v9.v")
    write(d/"ref.v",encode(patch(gold,"module contest_mac_v9","module mac_reference_v9")))
    env=dict(os.environ,PATH=os.pathsep.join((str(OSS),str(OSS.parent/"lib"),os.environ["PATH"])))
    cmd=[OSS/"iverilog.exe","-g2012","-s",TB.stem,"-o","mac.vvp","ref.v","src/contest_mac_v9.v",TB]
    subprocess.run(cmd,cwd=d,env=env,timeout=40,check=True)
    with (d/"tx.log").open("xb") as out:
        subprocess.run([OSS/"vvp.exe","mac.vvp"],cwd=d,env=env,timeout=60,stdout=out,check=True)
def inspect(d,local,dst):
    log=read(d/"tx.log")
    need(log.count("PASS direct MAC")==1 and "FATAL" not in log and "ERROR" not in log,"bad simulation")
    packets=[s for s in log.splitlines() if s.startswith("TX ")]
    need(len(packets)==36,"packets")
    for j,s in enumerate(packets):
        _,number,index,body=s.split()
        k=int(index)
        b=bytes.fromhex(body)
        need(len(b)==1494 and b[:8]==bytes.fromhex("55555555555555d5") and
             zlib.crc32(b[8:-4])==int.from_bytes(b[-4:],"little"),"bad FCS")
        head=b[22:42]
        need(b[8:14]==dst and b[14:22]==bytes.fromhex("024f535600020800") and
             head==ip(local) and sum(struct.unpack(">10H",head))%65535==0 and
             b[42:50]==bytes.fromhex("cb2acb2a05a80000"),"IP destination")
        need(int(number)==j and b[50:66]==struct.pack(">4sIHHHH",b"OSC9",0xca000000+j,k,1600,640,480) and
             b[66:72]==bytes.fromhex("000000000001") and
             b[78:82]==bytes([12+int(k==1599),6,7,2]) and
             any(b[82:146])==(j%3==2),"OSC9 changed")
    return dict(packets=len(packets),terminal=12,log=sha(d/"tx.log"),bench=sha(TB),
                reference=sha(d/"ref.v"),binary=sha(d/"mac.vvp"))

def identity(d,local,phy_name):
    dst=receiver(local)
    info=stream()
    items=files(d,dst,local)
    need({p.name for p in (d/"src").iterdir()}==set(items) and
         all((d/"src"/name).read_bytes()==b for name,b in items.items()),"stale input")
    return dict(name=d.name,seed=int(d.name[-1]),signed_reference=info,guard=proof(phy_name),
                private_receiver=digest(dst+ip(local)),inputs={k:digest(v) for k,v in items.items()},
                controller=sha(Path(__file__)),mac=inspect(d,local,dst),profile="diagnostic_identity")
def check(d,local):
    r=json.loads(read(d/"direct.json"))
    need(r==identity(d,local,r["guard"]["name"]),"source drift")
    return r
def create(local,phy_name,seed):
    need(seed in ("1","2","3"),"invalid seed")
    stream()
    proof(phy_name)
    dst=receiver(local)
    d=path("direct_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+"_s"+seed)
    src=d/"src"
    src.mkdir(parents=True)
    print(d.name,flush=True)
    for n,b in files(d,dst,local).items():write(src/n,b)
    mac_test(d)
    meta=identity(d,local,phy_name)
    write(d/"direct.json",encode(json.dumps(meta,sort_keys=True,indent=2)))
    check(d,local)
    print("PASS",meta["mac"]["packets"],"guard cycles",meta["guard"]["delay"],sha(d/"direct.json"),flush=True)
if __name__=="__main__":
    if len(sys.argv)==4:create(*sys.argv[1:])
    elif len(sys.argv)==3:print("VERIFIED",check(path(sys.argv[2]),sys.argv[1])["name"])
    else:raise ValueError("use LOCAL_ADDRESS PHY_PROOF SEED or LOCAL_ADDRESS RUN")
