"""Validate actual 8N2 pin traffic against independent packing and CRC."""
from component_board_v10 import ROOT,HERE,sys,Path,read,json,patch,sha,digest,path,need,write,os
from direct_board import OSS,subprocess
import binascii,struct
sys.path.insert(0,str(ROOT/"software/host_pc"))
from geometry_v10.region_status import Parser,decode

def coded(raw):
    return raw+struct.pack("<H",binascii.crc_hqx(raw,65535))

def packet(fid,epoch,mode):
    state=[0x60,0,0x20,0x58,0xe0][mode]
    field=0x39a54da5<<64 | 95150<<44 | 231457<<24 | 14522<<4 | 15
    if mode==1: field=0
    if mode==3: field=231457<<24
    body=b"\xa5\x4e"+struct.pack("<I",fid)+field.to_bytes(12,"little")+struct.pack("<HBB",epoch,state,0xd1)
    return coded(body)

def test(d,cfg,generate=False):
    top="tb_region_uart_v10"
    src=d/"src"
    inputs=[HERE/(top+".sv"),src/"region_record_v10.v",src/"latency_uart_v9.v",src/"uart_tx_8n2.v"]
    epoch=cfg["grid"]["epoch"]
    if generate:
        env=dict(os.environ,PATH=os.pathsep.join((str(OSS),str(OSS.parent/"lib"),os.environ["PATH"])))
        subprocess.run([OSS/"iverilog.exe","-g2012","-s",top,"-P",f"{top}.EPOCH={epoch}","-o","region_pin.vvp",
                        *inputs],cwd=d,env=env,timeout=30,check=True)
        with (d/"region_pin.log").open("xb") as fp:
            subprocess.run([OSS/"vvp.exe","region_pin.vvp"],stdout=fp,cwd=d,env=env,timeout=30,check=True)
    log=read(d/"region_pin.log")
    need("DRAINED" in log and not any(t in log for t in ("ERROR","FATAL")),"serial pin fault")
    data=bytes.fromhex("".join(t[5:] for t in log.splitlines() if t.startswith("BYTE ")))
    records=[]
    offsets=[]
    i=0
    while i<len(data):
        kind=data[i+1]
        need(data[i]==165 and kind in (57,77,78),"type")
        n=20 if kind==57 else 24
        raw=data[i:i+n]
        if kind==78:
            offsets.append(i)
            records.append(raw)
        i+=n
    expect=[packet(256+i,epoch,i) for i in range(4)]+[packet(262,epoch,4),packet(263,epoch,4)]
    need(i==len(data) and records==expect,"wire format "+str([(k.hex(),v.hex()) for k,v in zip(records,expect) if k!=v]))
    for step in (1,2,3,5,7,19,24,64,8192):
        parser=Parser()
        all_rows=[]
        for i in range(0,len(data),step):all_rows+=parser.push(data[i:i+step])
        need(not parser.buf and not any(parser.counters[t] for t in ("discard","crc_error","malformed")),
             "parser desync")
        fr=[t for t in all_rows if t["kind"]=="regions"]
        need(fr==list(map(decode,expect)) and [t["ok"] for t in fr]==[1,0,0,0,0,0] and
             [t["pair"] for t in all_rows if t["kind"]=="commit"]==[256,257,258,259,262,263] and
             [t["pair"] for t in all_rows if t["kind"]=="status"]==[256,261,262,263],"order")
    # The region checksum deliberately contains A54D and A539. Never interpret
    # a damaged payload as a new D1. Allow unrelated reports to re-synchronize.
    sample=expect[0]
    for bit in range(192):
        bad=bytearray(sample)
        bad[bit//8]^=1<<(bit%8)
        try:decode(bytes(bad))
        except ValueError:pass
        else:raise ValueError("corruption accepted")
    for i in range(1,24):
        parser=Parser()
        rows=parser.push(sample[:i]+expect[1]+expect[2]+expect[3])
        need([t for t in rows if t["kind"]=="regions"][-1]==decode(expect[3]),"resync")
    return {p.name:sha(p) for p in inputs+[d/"region_pin.log",d/"region_pin.vvp",Path(__file__),
               ROOT/"software/host_pc/geometry_v10/region_status.py",ROOT/"software/host_pc/geometry_v10/camera_status.py"]}

if __name__=="__main__":
    d=path(sys.argv[1])
    cfg=json.loads((d/"component.json").read_bytes())
    print("UART PASS",test(d,cfg,sys.argv[2:]==["--generate"])["region_pin.log"])
