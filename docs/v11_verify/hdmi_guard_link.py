"""Independent local-only cross-check of staged RGMII and UART pins.

Only temporary Verilog testbenches are generated. The wire test reads no
network interface, opens no serial port and never logs Ethernet headers.
"""
from hashlib import sha256
from pathlib import Path
import argparse
import json
import os
import re
import struct
import subprocess
from tempfile import TemporaryDirectory
from hdmi_panel_scan import ROOT,HERE,OSS,MODEL
import hdmi_guard_port as port

ACTIONS=dict(QUIET=(port.mode(1,888,1),29),STATUS=(0,30),
             NORMAL=(port.mode(0,888,0),31),RETRY=(0x40,32),AFTER=(0,33))
LEGACY=struct.pack("<2sIII",b"\xa5\x3a",123456,0x11223344,111)


def make(template,top):
    def extract(pattern):
        rows=re.findall(pattern,top,re.S)
        if len(rows)!=1:raise ValueError("unrecognized staged top")
        return rows[0]
    por=extract(r"reg \[22:0\] por;\s+always @\(posedge clk\)[^\n]+")
    release=extract(r"\(\* syn_preserve=1 \*\) reg guard_release;.*?assign rstn_out=guard_release;")
    fragments=dict(MAIN=extract(r"hdmi_guard_v15 hd\(.*?\);"),
                   POR=por+"\n    "+release,
                   UART=extract(r"latency_uart_v9 witness\(.*?\);"),
                   ETH=extract(r"GTP_ODDR_E1 ethclock\(.*?endgenerate"),
                   TIMING=(LEGACY+port.crc(LEGACY))[::-1].hex())
    fragments.update({name:port.encode(*params)[::-1].hex() for name,params in ACTIONS.items()})
    for k,v in fragments.items():
        if template.count("@"+k+"@")!=(2 if k=="RETRY" else 1):raise ValueError(k)
        template=template.replace("@"+k+"@",v)
    return template.encode()


def check_uart(out):
    data=bytes.fromhex("".join(re.findall(r"^RX ([0-9a-fA-F]{2})$",out,re.M)))
    if len(data)!=236 or data[:20]!=b"\xa5\x39"+bytes(18):raise ValueError("A539")
    legacy={}
    for offset in (20,44,68):
        packet=data[offset:offset+24]
        if packet[0]!=0xa5 or port.crc(packet[:22])!=packet[22:]:raise ValueError("CRC")
        legacy[packet[1]]=packet
    if (set(legacy)!={0x4d,0x4e,0x3b} or legacy[0x4e][21]!=0xd1 or
            legacy[0x4d][21]!=0xc1 or legacy[0x3b][2:14]!=LEGACY[2:] or
            struct.unpack("<Q",legacy[0x3b][14:22])[0]<=111):
        raise ValueError("lost ordinary telemetry or original timing response")
    snapshots=[]
    for i,key in enumerate(("QUIET","STATUS","NORMAL","RETRY","RETRY","AFTER")):
        buf=data[92+24*i:116+24*i]
        snapshots.append(port.decode(buf,*ACTIONS[key]))
    if ([s["controls"] for s in snapshots]!=[1,1,2,3,3,3] or
            snapshots[1]["applied"]!=9 or snapshots[-1]["applied"]!=0 or
            not snapshots[-1]["failed"] or snapshots[-1]["retries"]!=3 or
            not all(s["published16"]==987 and s["skipped8"]==22 and
                    s["g25_high"] and s["live"] for s in snapshots)):
        raise ValueError("unexpected guard word mapping")
    return "PASS 236 UART pin bytes, A539/3B/4D/4E, six A55F responses, matching CRC, nonce and state"


def run(name):
    if not re.fullmatch(r"guard(?:42|30)_\d{8}_\d{6}_\d{6}_s[123]",name):raise ValueError(name)
    d=ROOT/".sim_out/pds_v10"/name
    s=d/"src"
    rtl=[s/(n+".v") for n in ("ms7210_v8","ms7210_rom_v8","xyz8_v12","contest_mac_v9",
                               "latency_uart_v9","uart_tx_8n2")]
    top=s/"contest_board_v9.v"
    template=HERE/"hdmi_guard_link.sv"
    manifest=d/"assembly.json"
    table=json.loads(manifest.read_bytes())["files"]
    def snapshot():
        h={}
        for f in (MODEL,*rtl,top,template,manifest,Path(__file__),Path(port.__file__)):
            if f.resolve(strict=True)!=f:raise ValueError("redirected source")
            digest=sha256(f.read_bytes()).hexdigest()
            if f.parent==s and digest!=table[f.name]:raise ValueError("staged source changed")
            h[f.name]=digest
        return h
    before=snapshot()
    bench=make(template.read_text(),top.read_text())
    env=dict(os.environ,PATH=os.pathsep.join([str(OSS/"bin"),str(OSS/"lib"),os.environ["PATH"]]))
    with TemporaryDirectory(dir=ROOT/".sim_out/v11") as wd:
        (Path(wd)/"check.sv").write_bytes(bench)
        for module in ("hdmi_guard_shared_reset","hdmi_guard_link"):
            cmd=[OSS/"bin/iverilog.exe","-g2012","-s",module,"-s","GRS_INST",
                 "-o","top.vvp",MODEL,*rtl,"check.sv"]
            rc=subprocess.run(cmd,cwd=wd,env=env,capture_output=True,text=True,timeout=120)
            if rc.returncode or re.search(r"error|expects|pruning|padding",rc.stderr,re.I):
                raise RuntimeError(rc.stderr[-550:])
            result=subprocess.run([OSS/"bin/vvp.exe","top.vvp"],cwd=wd,env=env,
                                  capture_output=True,text=True,timeout=600)
            lines=re.findall(r"^PASS .+$",result.stdout,re.M)
            if result.returncode or len(lines)!=1 or "FATAL" in result.stdout+result.stderr:
                raise RuntimeError(result.stdout[-350:]+result.stderr[-220:])
            print(lines[0],flush=True)
            if module=="hdmi_guard_link":print(check_uart(result.stdout))
    if before!=snapshot():raise RuntimeError("input drift")
    print("Fixture",sha256(bench).hexdigest())


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("name")
    run(cli.parse_args().name)
