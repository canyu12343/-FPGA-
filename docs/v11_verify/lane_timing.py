"""E99 header timing experiment. Independent assembly; never a programming source.

Only the registered serializer changes. The staged MAC, receiver and boot
profile stay private. Emit a fresh design with exactly the original clocks.
"""
import argparse
import os
import re
import zlib
import json
import subprocess
import struct
from pathlib import Path
from portable_e99 import (MAC,PROJECTS,HERE,FOLDER,HEADER,lf,read,sha,dump,check,verify,
                          project,render,datetime,address,elaborate)
from cloud_pins import certified

RTL=FOLDER.parent/"osc9_header_v12.v"
TB=HERE/"tb_osc9_header_v12.sv"
STAMP=r"lane_\d{8}_\d{6}_\d{6}_s[123]"


def alter(content):
    def replace(a,b):
        nonlocal content
        check(content.count(a)==1,"base MAC does not match")
        content=content.replace(a,b)
    replace(b"    reg [1167:0] hdr;\n",b"")
    replace(b"    reg [10:0] pos;",b"""    reg [10:0] pos;
    wire [7:0] header_byte;
    osc9_header_v12 #(.PREFIX(PREFIX)) bytes(
        clk,rst,start && !busy,pos==0,app,cert,header_byte);""")
    replace(b"hdr<={PREFIX,app,cert};last_packet<=last;",b"last_packet<=last;")
    replace(b"xyz_header:hdr[1167:1160]",b"xyz_header:header_byte")
    replace(b"                    hdr<={hdr[1159:0],8'b0};\n",b"")
    return content+b"\n"+lf(read(RTL))


def trial(run):
    check(re.fullmatch(STAMP,run),"invalid name")
    path=PROJECTS/run
    check(path.resolve()==path,"project path")
    return path


def contents(parent,d):
    ipv4,mac=address()
    a,_,_=verify(parent,ipv4,mac)
    p=project(parent)
    src,profile,_,_=render(d,ipv4,mac)
    # Same files, including the same VLAN-free IP prefix and SDC. The only
    # path-dependent bytes before the intervention are the ROM locations.
    check(set(src)==set(a["files"]),"inventory")
    for k,b in src.items():
        dest=b.replace((d/"src").as_posix().encode(),(p/"src").as_posix().encode()) if k==HEADER else b
        check(read(p/"src"/k)==dest,"variant source differs "+k)
    check(profile["profile"]==a["profile"],"camera identity changed")
    mac0=src[MAC]
    src[MAC]=alter(mac0)
    note=dict(mode="lane_timing_only",seed=int(d.name[-1]),
              base=parent,epoch=99,for_board=False,project=sha(read(p/"assembly.json")),
              script=sha(lf(read(Path(__file__)))),test=sha(lf(read(TB))),module=sha(lf(read(RTL))),
              expected={k:sha(b) for k,b in src.items()})
    return src,note,mac0


def check_packets(data):
    check(len(data)==64*1494,"length")
    for j in range(64):
        p=data[j*1494:(j+1)*1494]
        i=j+8
        last=i%3==0
        index=1599 if last else 21*i
        header=struct.pack(">4sIHHHHIHHIBBBB",b"OSC9",0x1a2b3c00+i,index,1600,640,480,
                           0x7c43e10a,99,(0xfff0+i)&65535,0x12345678+i,14+last,6,7,2)
        check(p[:8]==b"\x55"*7+b"\xd5" and p[50:82]==header,"prefix or app header")
        if last:check(p[82:146]==bytes(range(i,i+64))[::-1],"terminal certificate")
        check(p[-4:]==struct.pack("<I",zlib.crc32(p[8:-4])),"frame FCS")
        check(len(p[146:-4])==1344 and p[146:-4:7]==bytes(range(192)),"sample latency")
    return sha(data)


def gate(run):
    d=trial(run)
    parent=json.loads(read(d/"assembly.json"))["base"]
    src,note,reference=contents(parent,d)
    check(read(d/"assembly.json")==dump(note) and
          {f.name:sha(read(f)) for f in (d/"src").iterdir()}==note["expected"],"source drift")
    check(read(d/"ref.v")==reference.replace(b"module contest_mac_v9",b"module reference_mac_v12"),
          "wrong reference")
    q=read(d/"sim.log")
    check(b"PASS 64 packets 8 aborts" in q and b"FATAL" not in q and
          not re.search(rb"error|unknown module|dangling|expects|pruning|padding|too (many|few)",
                        read(d/"elab.log"),re.I),"elaboration or simulation")
    check(read(d/"proof.json")==dump(dict(elab=sha(read(d/"elab.log")),
          sim=sha(q),bytes_sha=check_packets(read(d/"emitted.bin")),vvp=sha(read(d/"eq.vvp")))),
          "proof drift")
    return note


def stage(parent,seed):
    check(seed in [1,2,3],"seed")
    run="lane_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+"_s"+str(seed)
    d=trial(run)
    src,note,reference=contents(parent,d)
    certified(parent,*address())
    (d/"src").mkdir(parents=True,exist_ok=False)
    print(run,flush=True)
    for k,b in src.items():
        with (d/"src"/k).open("xb") as f:f.write(b)
    (d/"assembly.json").write_bytes(dump(note))
    exe=Path(os.getenv("PG200_OSS","D:/cerc01/oss-cad-suite"))
    cmd=exe/"bin/iverilog.exe"
    elaborate(d,cmd)
    env=dict(os.environ,PATH=f"{exe}/bin;{exe}/lib;"+os.environ["PATH"])
    (d/"ref.v").write_bytes(reference.replace(b"module contest_mac_v9",b"module reference_mac_v12"))
    with (d/"sim.log").open("xb") as log:
        for args in ([cmd,"-g2012","-s",TB.stem,"-o","eq.vvp",TB,"ref.v","src/"+MAC,"src/xyz8_v12.v"],
                     [exe/"bin/vvp.exe","eq.vvp"]):
            subprocess.run(args,cwd=d,check=True,env=env,stdout=log,stderr=subprocess.STDOUT,timeout=420)
    (d/"proof.json").write_bytes(dump(dict(elab=sha(read(d/"elab.log")),
        sim=sha(read(d/"sim.log")),bytes_sha=check_packets(read(d/"emitted.bin")),vvp=sha(read(d/"eq.vvp")))))
    check(gate(run)==note,"proof")
    print("PASS",run,sha(read(d/"proof.json")))


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("run")
    parser.add_argument("--stage",type=int,choices=(1,2,3))
    opt=parser.parse_args()
    if opt.stage:stage(opt.run,opt.stage)
    else:print("Verified",opt.run,gate(opt.run)["mode"])
