"""Real two-wire pin simulations plus the UART stream and meter tests."""
from lab_wire import ROOT,HERE,BASE,OSS,encode,need,read,write,patch,digest,sha,Path,os,sys,json,datetime,subprocess
from camera_overlay import METER,overlay
import binascii,re,struct
ANCHOR="direct_20261221_161231_159564_s1"
SRC=BASE/ANCHOR/"src"
OLD=HERE.parent/"v9_verify"
SCCB=HERE/"tb_camera_sccb_v10.sv"
METER_TB=HERE/"tb_exposure_v10.sv"
UART=OLD/"tb_latency_uart_v9.sv"
CHECKS={"meter":["PASS ROI"],"sccb":["PASS SCCB","PASS missing VSYNC","PASS NACK"],"uart":["PASS echo"]}
def binary(data):
    return data+struct.pack("<H",binascii.crc_hqx(data,65535))
def stimulus():
    items=[(0xffffffff,0xfff30001),(7,16),(7,16),(7,17),(8,0x22),(12,0x33),(13,0xff000000),(14,0x55),(19,0x66)]
    raw=[binary(struct.pack("<HIII",0x3aa5,k,0x4a2e5a00+n,t)) for n,(k,t) in enumerate(items)]
    raw[2]=raw[2][:-1]+bytes([raw[2][-1]^1])
    return raw

def uart_files():
    data=b"\xa5\x4d"+bytes(range(2,21))+b"\xc1"
    s=patch(read(UART),"fid,stamp,tick);",f"fid,stamp,tick,sample,176'h{data[::-1].hex()});")
    s=patch(s,"bytes!=samples*20+replies*24 || bytes!=136","bytes!=samples*44+replies*24 || bytes!=184")
    # Two additional 24-byte records at 11 bits x 29 ticks plus the gap.
    # Keep all RX stimulus timings and require the whole TX queue to drain.
    s=patch(s,"clocks(12500);", """clocks(12500+2*24*324);
        if(u.have_report || u.have_camera || u.have_reply || u.busy || u.start || u.left || u.tail)
            $fatal(1,"UART did not drain");""")
    return encode(s),data

def validate_uart(d):
    _,raw=uart_files()
    b=(d/"reply.bin").read_bytes()
    need(len(b)==184,"wire length")
    stamps={int(k):int(v) for k,v in re.findall(r"ACCEPT (\d+) (\d+)",read(d/"uart.log"))}
    hist=[]
    while b:
        need(b[0]==165 and b[1] in (57,59,77),"unknown header")
        n=20 if b[1]==57 else 24
        need(len(b)>=n,"short field")
        hist.append(b[:n])
        b=b[n:]
    need([p for p in hist if p[1]==57]==[b"\xa5\x39"+bytes(range(2,20))]*2,"legacy")
    need([p for p in hist if p[1]==77]==[binary(raw)]*2,"camera")
    echoes=[p for p in hist if p[1]==59]
    need(len(echoes)==4 and hist[0][1]==57,"priority")
    for n,p in zip((0,1,5,7),echoes):
        key,token,ts,when=struct.unpack("<IIIQ",p[2:-2])
        need(p[2:14]==stimulus()[n][2:14] and binary(p[:-2])==p and when==stamps[key] and
             2**32<when<2**32+200000,"arrival, ticket or CRC")
def locate(name):
    need(re.fullmatch(r"camproof_\d{8}_\d{6}_\d{6}",name),"id")
    return ROOT/".sim_out/v10"/name
def scripts():
    return {p.name:sha(p) for p in [Path(__file__),HERE/"camera_overlay.py",METER,SCCB,METER_TB,UART]}
def payload():
    data=overlay(SRC)
    data.update({p.name:p.read_bytes() for p in [METER,SCCB,METER_TB]})
    for n in ("uart_tx_8n2.v","i2c_master.v","ov5640_init_rom_v4.v"):
        data[n]=(SRC/n).read_bytes()
    data["tb_latency_uart_v9.sv"]=uart_files()[0]
    data["rx.hex"]=encode("".join(f"{v:02x}\n" for v in b"".join(stimulus())))
    return data
def result(d):
    files=payload()
    need(all((d/n).read_bytes()==b for n,b in files.items()),"source drift")
    for key,tags in CHECKS.items():
        s=read(d/(key+".log"))
        need(all(s.count(tag)==1 for tag in tags) and not re.search("FAIL|ERROR|FATAL",s),"test "+key)
    validate_uart(d)
    outputs={p.name:sha(p) for p in list(d.glob("*.log"))+list(d.glob("*.vvp"))+[d/"reply.bin"]}
    return dict(name=d.name,scripts=scripts(),anchor=ANCHOR,inputs={n:digest(b) for n,b in files.items()},
                outputs=outputs,passed=True)
def verify(name):
    d=locate(name)
    need(d.resolve()==d and result(d)==json.loads(read(d/"proof.json")),"invalid proof")
    return dict(name=name,sha=sha(d/"proof.json"))
def run():
    d=locate("camproof_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    d.mkdir()
    print(d.name,flush=True)
    for n,b in payload().items():write(d/n,b)
    env=dict(os.environ,PATH=os.pathsep.join((str(OSS),str(OSS.parent/"lib"),os.environ["PATH"])))
    for key,top,files in [
        ("meter",METER_TB.stem,[METER.name]),
        ("sccb",SCCB.stem,["ov5640_dual_init_sync.v","ov5640_init_rom_v4.v","i2c_master.v"]),
        ("uart",UART.stem,["uart_tx_8n2.v","latency_uart_v9.v"])]:
        cmd=[OSS/"iverilog.exe","-g2012","-s",top,"-o",key+".vvp",top+".sv",*files]
        subprocess.run(cmd,cwd=d,env=env,check=True,timeout=60)
        with (d/(key+".log")).open("xb") as out:
            proc=subprocess.run([OSS/"vvp.exe",key+".vvp"],cwd=d,env=env,timeout=150,stdout=out,stderr=subprocess.STDOUT)
        print(read(d/(key+".log"))[-600:],flush=True)
        proc.check_returncode()
    write(d/"proof.json",encode(json.dumps(result(d),sort_keys=True,indent=2)))
    print("PASS",verify(d.name))
if __name__=="__main__":
    if len(sys.argv)==1:run()
    else:print(verify(sys.argv[1]))
