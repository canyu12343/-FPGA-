"""Offline PDS implementation and evidence readback for a V17 candidate.

The gate is disjoint from the live programmer. No ports, USB or flash.
The earlier V16 source lock, verified layout and site constraints stay intact.
"""
import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import detail_panel as top
import detail_scan as scan
import hdmi_guard_test as bridge
import hdmi_guard_sta as timing
from cloud_postroute import module
from screen_gate import check_video
from optical_gate import queue
from dev_pixels import require,sha

layout=top.profile
PINS="instance"
BIT="prj_tasks/pnr_1/generate_bitstream/contest_board_v9.sbit"


def fresh(d):
    for f in ("build.log","status.log","prj_tasks",top.base.EVIDENCE,layout.NAME,top.ROUTE):
        require(not (d/f).exists(),"use a new build directory")


def qualify(d):
    top.verify(d)
    elab=(d/"elab.log").read_text(errors="replace")
    require(not re.search(r"(?i)error|unknown module|dangling|expects|pruning|padding|too (many|few)",elab),
            "elaboration")
    result=scan.validate(d,json.loads((d/top.RECEIPT).read_bytes()))
    parent=json.loads((top.base.project(top.SOURCE)/"assembly.json").read_bytes())
    pinned=scan.suite.rtl.target(parent["display_parent"])/"summary.json"
    require(result["packet_trial"]==sha(pinned),"changed source packet proof")
    return result


def prepare(d):
    fresh(d)
    proof=qualify(d)
    trial=bridge.simulate(d/"src")
    require(len(trial["checks"])==4 and not trial["physical"],"missing bridge simulation")
    # Identify the real V17 exercises explicitly. No V16 receipt is reused.
    report=dict(engine="detail_v17_verilator",synthetic=True,physical=False,run=d.name,
                detail=sha(d/top.RECEIPT),assembly=proof["assembly"],bridge=trial)
    with (d/top.base.EVIDENCE).open("xb") as f:f.write(top.base.dump(report))
    content,stamp=layout.material(d,PINS)
    folder=d/layout.NAME
    folder.mkdir()
    for k,data in content.items():
        with (folder/k).open("xb") as f:f.write(data)
    require(layout.inputs(d,PINS)[1]==stamp,"constraints")
    return stamp


def report(d):
    evidence=qualify(d)
    meta=json.loads((d/top.base.EVIDENCE).read_bytes())
    require(meta["engine"]=="detail_v17_verilator" and meta["run"]==d.name and
            not meta["physical"] and meta["synthetic"] and meta["assembly"]==evidence["assembly"] and
            meta["detail"]==sha(d/top.RECEIPT) and meta["bridge"]==bridge.simulate(d/"src"),"input evidence")
    route=layout.confirm(d)
    require(route["profile"]==PINS and route["clocks"]["sites"]==layout.probe.SITE,"PLL")
    sta=timing.validate(d)
    gray=queue(d)
    require(sta["gray_dff_count"]==gray["count"]==24 and len(sta["clocks"])==5,
            "clock or Gray count")
    bit=d/BIT
    require(bit.resolve()==bit and bit.stat().st_size>10000,"missing output")
    xyz=module(d/"prj_tasks/pnr_1/place_route/contest_board_v9.ror")
    result=dict(run=d.name,sha=sha(bit),sta=sta,queue=gray,placed_xyz=xyz,
                video_delays=check_video(d),implementation=route,internal_pass=sta["internal_pass"],
                external_pass=None,screen_verified=False,programmed=False,reader=sha(Path(__file__)))
    print("POST",d.name,result["sha"],sta["gates"],sta["resources"])
    print("WNS",{k:v["wns"] for k,v in sta["clocks"].items()})
    print("PORTS",len(sta["unconstrained"]),"external signoff pending")
    return result


def route(d):
    exe=Path(os.environ.get("PG200_PDS","D:/PDS_2025.2/PDS_2025.2-ads/bin"))/"pds_shell.exe"
    require(exe.is_file() and shutil.disk_usage(d).free>=10*1024**3,"PDS or disk")
    probe=subprocess.run(["tasklist","/FI","IMAGENAME eq pds_shell.exe","/FO","CSV","/NH"],
                         capture_output=True,timeout=40,check=True)
    require(b"pds_shell.exe" not in probe.stdout.lower(),"another layout is running")
    print("PROFILE",prepare(d),flush=True)
    env=dict(os.environ,GBE_V9_SEED=d.name[-1])
    mark=lambda s:datetime.now().astimezone().isoformat()+" "+s+" "+d.name+"\n"
    with (d/"status.log").open("x",encoding="ascii") as status:
        status.write(mark("START"));status.flush()
        try:
            with (d/"build.log").open("xb") as f:
                p=subprocess.run([exe,"-file",(d/layout.NAME/"run.tcl").as_posix()],cwd=d,env=env,
                                 stdout=f,stderr=subprocess.STDOUT,timeout=10800)
            log=(d/"build.log").read_text(errors="replace")
            require(not p.returncode and re.search("^GBE_V9_COMPLETE",log,re.M) and
                    not re.search(r"^E:|Adm-4096",log,re.M),"PDS failed")
        except BaseException:
            status.write(mark("FAILED"))
            raise
        status.write(mark("DONE"))
    result=report(d)
    with (d/top.ROUTE).open("xb") as f:f.write(top.base.dump(result))
    require(result["internal_pass"],"internal checks failed")


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("run")
    cli.add_argument("--implement",action="store_true")
    args=cli.parse_args()
    directory=top.base.project(args.run)
    if args.implement:route(directory)
    else:
        checked=report(directory)
        require(top.base.dump(checked)==top.base.read(directory/top.ROUTE) and checked["internal_pass"],
                "invalid routing record")
