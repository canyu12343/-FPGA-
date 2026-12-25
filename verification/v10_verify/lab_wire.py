"""Stage a private, short PG200 test stream. No changes to production files.

No raw host identifier leaves this machine. Frames are deliberately distinct
from the camera and depth protocols. The simulator checks the emitted bytes.
"""
from board_stage import ROOT,REF,BASE,need,Path,sha,read,write,re,sys,json
from datetime import datetime
import struct,zlib,subprocess,socket,os,ipaddress,hashlib
HERE=Path(__file__).parent
LAB=ROOT/"hardware/pds_board_vga64/lab_v10"
OSS=Path('D:/cerc01/oss-cad-suite/bin')
PORTS={"clk","rstn","uart_tx","cam1_reset","cam2_reset","mdio","mdc","txc","txctl","rstn_out",
       *[f"led[{i}]" for i in range(8)],*[f"txd[{i}]" for i in range(4)]}
ID=re.compile(r"lab_\d{8}_\d{6}_\d{6}$")
def path(name):
    need(ID.fullmatch(name),"unknown run")
    return BASE/name
def digest(b):return hashlib.sha256(b).hexdigest()
def encode(s):return s.encode('utf8')
def patch(s,a,b):
    need(s.count(a)==1,"source anchor "+a)
    return s.replace(a,b)
def ip(dst):
    raw=bytes.fromhex('450005bc0000400040110000c0a84d02')+socket.inet_aton(dst)
    total=sum(struct.unpack('>10H',raw))
    while total>>16:total=(total&0xffff)+(total>>16)
    return raw[:10]+struct.pack('>H',65535-total)+raw[12:]
def mac(dst,local,src):
    need(len(dst)==6 and not dst[0]&1 and any(dst),"a dedicated receiver MAC is required")
    need(local in ("192.168.137.1","192.168.77.1"),"unexpected address")
    s=patch(src,"module contest_mac_v9","module lab_mac_v10")
    s=patch(s,"input wire clk,rst,start,","input wire clk,rst,start,broadcast,")
    s=patch(s,"localparam [399:0] PREFIX","wire [399:0] PREFIX")
    s=patch(s,"48'hffffffffffff,","(broadcast?48'hffffffffffff:48'h"+dst.hex()+"),")
    s=patch(s,"160'h450005bc0000400040112787c0a84d02ffffffff,",
            "(broadcast?160'h"+ip("255.255.255.255").hex()+":160'h"+ip(local).hex()+"),")
    s=patch(s,"64'hcb2acb2a05a80000","64'hcb2ccb2c05a80000")
    return patch(s,"32'h4f534339","32'h4c313054")
def observe(s):
    s=patch(s,"module phy_v8","module lab_phy_v10")
    s=patch(s,"output reg link,found);","""output reg link,found,
         output wire tick,ta,output wire [4:0] trace_op,trace_phy,
         output wire [15:0] trace_val);""")
    return patch(s,"endmodule","""assign tick=(!rst && idle==0 && div==0 && count==64 && !write);
 assign ta=ta_ok;assign trace_op=op;assign trace_phy=phy;assign trace_val=val;
endmodule""")
def outputs(dst,local):
    f=REF/"src"
    src=read(f/"io_v8.fdc").splitlines()
    lines=[]
    for s in src:
        m=re.search(r"\{p:([^}]+)\}",s)
        if m:
            if m[1] in PORTS:lines.append(s)
        elif s.startswith("create_generated_clock") or "{clk_27m}" in s and s.startswith("create_clock") or s=="set_false_path -from [get_ports {rstn}]":
            lines.append(s)
    lines.append("set_clock_groups -asynchronous -group [get_clocks {clk_27m}] -group [get_clocks {pix74}] -group [get_clocks {mac125}]")
    fdc="\n".join(lines)+"\n"
    need(set(re.findall(r"\{p:([^}]+)\} \{PAP_IO_LOC\}",fdc))==PORTS,"missing pin")
    tcl=read(f/"build.tcl").replace("contest_board_v9","lab_board_v10").replace("GBE_V9_COMPLETE","LAB_V10_COMPLETE")
    srcs={"lab_phy_v10.v":encode(observe(read(f/"phy_v8.v"))),
          "lab_mac_v10.v":encode(mac(dst,local,read(f/"contest_mac_v9.v"))),
          "io_v8.fdc":encode(fdc),"build.tcl":encode(tcl)}
    for name in ("io_clocks_v8.v","uart_tx_8n2.v"):srcs[name]=(f/name).read_bytes()
    for name in ("lab_board_v10.v","lab_meter_v10.v"):srcs[name]=(LAB/name).read_bytes()
    return srcs

def crc8(b):
    v=0
    for n in b:
        v^=n
        for _ in range(8):v=((v<<1)^7 if v&128 else v<<1)&255
    return v

def test(d,dst,local):
    src=d/"src"
    env=dict(os.environ,PATH=os.pathsep.join((str(OSS),str(OSS.parent/"lib"),os.environ['PATH'])))
    def run(cmd,file):
        with (d/file).open("xb") as out:
            rc=subprocess.run([str(OSS/cmd[0])]+cmd[1:],cwd=d,env=env,stdout=out,stderr=subprocess.STDOUT)
        if rc.returncode:raise ValueError(str(rc.returncode)+" "+read(d/file)[-900:])
    vs=[str(f) for f in src.glob("*.v")]
    run(["iverilog.exe","-g2012","-i","-s","lab_board_v10","-tnull",*vs],"board.log")
    run(["iverilog.exe","-g2012","-s","tb_lab_meter_v10","-o","unit.vvp",
         *vs,str(HERE/"tb_lab_meter_v10.v")],"compile.log")
    run(["vvp.exe","unit.vvp"],"test.log")
    packets=0
    old={}
    passes=0
    for line in read(d/"test.log").splitlines():
        if line.startswith("PASS "):passes+=1
        if not line.startswith("PK "):continue
        _,stage,t,val=line.split()
        frame=bytes.fromhex(val)
        need(len(frame)==1494 and frame[:8]==b'\x55'*7+b'\xd5' and
             zlib.crc32(frame[8:-4])==int.from_bytes(frame[-4:],"little"),"FCS")
        j=int(stage)
        need(frame[8:14]==(b"\xff"*6 if j>=5 else dst),"receiver")
        addr="255.255.255.255" if j>=5 else local
        hdr=frame[22:42]
        need(hdr==ip(addr) and sum(struct.unpack('>10H',hdr))%65535==0,"IPv4 checksum")
        need(frame[42:50]==bytes.fromhex("cb2ccb2c05a80000") and frame[50:54]==b'L10T'
             and frame[54]==j and int.from_bytes(frame[60:62],"big")==1600,"bench protocol")
        if j in old:need(int(t)-old[j]==[0,125000,12500,4167,2604,2604,125000][j],"wrong rate")
        old[j]=int(t)
        packets+=1
    need(passes==1 and set(old)==set(range(1,7)),"missing steps")
    raw=(d/"uart.bin").read_bytes()
    for k in range(len(raw)//30):
        b=raw[k*30:k*30+30]
        need(b[:2]==b'\xa5K' and crc8(b[:29])==b[29] and int.from_bytes(b[2:4],"little")==k
             and int.from_bytes(b[20:22],"little")==0x796d and not b[4]&128,"bad UART")
    need(len(raw)//30>=150,"short trace")
    return dict(packets=packets,records=len(raw)//30,phases=6,uart=sha(d/"uart.bin"),udp=sha(d/"test.log"))

def make(dst,local):
    d=BASE/("lab_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    src=d/"src"
    src.mkdir(parents=True)
    print(d.name,flush=True)
    files=outputs(dst,local)
    for name,b in files.items():write(src/name,b)
    proof=test(d,dst,local)
    proof.update(files={name:digest(b) for name,b in files.items()},adapter=digest(dst+ip(local)),
                 builder=sha(Path(__file__)),test=sha(HERE/"tb_lab_meter_v10.v"))
    write(d/"inputs.json",encode(json.dumps(proof,sort_keys=True)))
    print("PASS",proof["packets"],proof["records"],flush=True)
def verify(name,dst,local):
    d=path(name)
    proof=json.loads(read(d/"inputs.json"))
    files=outputs(dst,local)
    need(proof["files"]=={name:digest(b) for name,b in files.items()} and
         all((d/"src"/n).read_bytes()==b for n,b in files.items()) and
         {p.name for p in (d/"src").iterdir()}==set(files),"stale sources")
    need(proof["builder"]==sha(Path(__file__)) and proof["test"]==sha(HERE/"tb_lab_meter_v10.v") and
         proof["adapter"]==digest(dst+ip(local)) and proof["uart"]==sha(d/"uart.bin") and
         proof["udp"]==sha(d/"test.log"),"wrong build or receiver")
    return d

if __name__=="__main__":
    dst=bytes.fromhex(os.environ["PG200_LOCAL_MAC"].replace("-",""))
    if len(sys.argv)==2:make(dst,sys.argv[1])
    else:print(verify(sys.argv[2],dst,sys.argv[1]).name,"verified")

