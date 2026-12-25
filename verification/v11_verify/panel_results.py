"""Build one air-gapped status page from the December 23 hardware receipts.

This deliberately uses a fixed campaign. It cannot scan for photographs,
select a favourable time range, talk to a board, or fabricate live frames.
"""
from pathlib import Path
import argparse
import base64
import hashlib
import json
import re
import tempfile
import sys

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
DATA=ROOT/"board_test_kit/results_v11"
WORK=ROOT/".sim_out/v11"
UI=WORK/"display_ui"
sys.path.insert(0,str(ROOT/"hardware/pds_board_vga64/hdmi_ui_v16"))
import duo_meter
import duo_preview
import panel_preview
from panel_test import signature

METER="duo_meter_20261223_192254_846513"
BEFORE="optics_20261223_182558_415814"
REPLAY="panel_replay_20261223_193551_648129"
SCAN="wire_scan_20261223_193916_235544"
PAIR="hdmi_pair_20261223_190847_482574"
FULL="guard42_20261223_190630_523766_s1"
BIT="afd031dbf7ce9fc308f1419953ee6618250ff7b74c89d7f850a8663ab95e1a93"


def need(ok,message):
    if not ok:raise ValueError(message)


def file(path):
    need(path.resolve(strict=True)==path and path.is_file(),"unexpected path")
    return path.read_bytes()


def digest(path):
    return hashlib.sha256(file(path)).hexdigest()


def load(path):
    return json.loads(file(path))


def image(path):
    blob=file(path)
    need(blob[:8]==b"\x89PNG\r\n\x1a\n" and blob[16:24]==bytes.fromhex("00000500000002d0"),
         "expected 1280x720 PNG generated in the display test")
    return "data:image/png;base64,"+base64.b64encode(blob).decode("ascii")


def rates():
    status=load(DATA/METER/"status.json")
    clocks=load(DATA/METER/"ticks.json")
    rows=clocks["counters"]
    ticks=clocks["host_ns"]
    name,hz,bit=duo_meter.source(status["operator_program_record"])
    need(name==PAIR==status["run"] and bit==BIT==status["bit_sha256"] and hz==42
         and status["validated"] and status["internal_ok"] and status["mode_read_only"]
         and not status["depth_enabled"] and not status["crc"] and not status["gaps"] and not status["invalid"],
         "RGB565 receipt mismatch")
    need(len(ticks)==len(rows)==status["steady_packets"]==status["packets"]==481 and
         all(not r["errors"] and not r["fault"] and r["cam_flags"]==63 for r in rows) and
         all((r["seq"]-p["seq"])%256==1 for p,r in zip(rows,rows[1:])) and
         all(t>s for s,t in zip(ticks,ticks[1:])),"bad sample interval")
    wall=(ticks[-1]-ticks[0])*1e-9
    values={}
    for key in ("left","right","raster"):
        per=[(b[key]-a[key])%65536 for a,b in zip(rows,rows[1:])]
        sec=[sum(per[j:j+4]) for j in range(0,len(per),4)]
        need(sum(sec)==status["clocks"][key]["total"] and
             abs(sum(sec)/wall-status["clocks"][key]["per_sec"])<.0001,"wrong counter total")
        values[key]=dict(samples=sec,total=sum(sec),avg=round(sum(sec)/wall,4))
    need(set(values["raster"]["samples"])=={60} and
         all(set(values[k]["samples"])=={42,43} for k in ("left","right")),"changed sample set")
    with tempfile.TemporaryDirectory(dir=UI) as td:
        out=Path(td)/"generated.png"
        pair=tuple(round(values[key]["avg"]) for key in ("left","right"))
        panel_preview.save_raster(out,duo_preview.overlay(duo_preview.synthetic(),pair))
        template=image(out)
    return dict(values,duration=round(wall,3),packets=len(rows),duo=template)


def scenes():
    d=UI/SCAN
    report=load(d/"summary.json")
    src=ROOT/".sim_out/pds_v10"/FULL/"src"
    need(report["synthetic"] and not report["physical"] and report["commits"]==34
         and report["scans"]==79 and report["run"]==FULL and report["source"]==signature(src)
         and report["visible"]==79*1280*720 and report["cycles"]==79*1650*750,"wrong scan evidence")
    log=file(d/"scan.log").decode().splitlines()
    out=[];assets={};count=0
    for i,r in enumerate(report["scenes"]):
        n=r["scans"]
        need(r["index"]==i and f"PASS wire {i} frames {len(r['frames'])} scans {n} pixels {n*1280*720}" in log,
             "scan did not finish")
        group=[]
        for v in r["frames"]:
            seq=int(v["frame"])
            path=d/f"sim_{i}_{seq}.png"
            need(digest(path)==v["png"] and v["rgb"]==v["expected"],"altered RTL output")
            key=v["png"][:16]
            if key not in assets:assets[key]=image(path)
            group.append(dict(key=key,seq=seq,xyz=v["xyz"],zones=v["zones"],crc=f'{v["checksum"]:08X}'))
            count+=1
        out.append(group)
    need(len(out)==8 and count==34 and len(assets)==5,"changed vector set")
    return dict(groups=out,images=assets,scans=report["scans"],pixels=report["visible"])


def load_transport():
    old=load(DATA/BEFORE/"summary.json")
    raw=load(DATA/BEFORE/"timing.json")
    need(old["binding"]["run"]=="guard42_20261223_172515_812892_s1"
         and digest(DATA/BEFORE/"timing.json")==old["timing"] and old["matched"]==old["validated"]==328
         and abs(old["matched"]/raw["elapsed"]-old["rate"]["wall_hz"])<1e-6,"different baseline")
    s=load(DATA/REPLAY/"summary.json")
    rates=s["rates"]
    need(not s["physical"] and not s["network_opened"] and s["run"]==FULL
         and s["simulation"]==digest(ROOT/".sim_out/pds_v10"/s["parent"]/"pin_trial/summary.json")
         and rates["validated"]==sum(len(x["accepted"]) for x in s["checks"])==408
         and rates["packets"]==sum(x["packets"] for x in s["checks"])==696420
         and len(s["negative"])==6 and len(s["crosscheck"])==8,"wrong host replay")
    timing=file(WORK/"panelOracleA2.log").decode("utf-8-sig")
    need("PASS original and fast audit 192 frames" in timing,"wrong comparison")
    ms=[float(x) for x in re.findall(r"(?:Python|panel) ms \[p50,p95,max\] \[\s*([0-9.]+)",timing)]
    need(len(ms)==2 and all(t>0 for t in ms),"missing times")
    return dict(before=old["rate"]["wall_hz"],replay=rates["host_rate"],packets=rates["packets"],
                times=ms,frames=rates["validated"],previous=old["matched"])


def route():
    import panel_route_profile as profile
    import hdmi_guard_sta as sta
    import optical_gate
    d=ROOT/".sim_out/pds_v10"/FULL
    checked=profile.confirm(d)
    data=sta.validate(d)
    need(checked and checked==load(d/profile.PROOF) and checked["profile"]=="instance"
         and optical_gate.get(optical_gate.timing(FULL))["sta"]==data and data["internal_pass"]
         and len(data["clocks"])==5,"current offline signoff absent")
    return dict(lut=data["resources"]["lut"],grid=data["resources"]["grid"],apm=data["resources"]["apm"],
                wns={k:round(v["wns"],3) for k,v in data["clocks"].items()},
                external=len(data["unconstrained"]))


def build(signed):
    datum=dict(board=rates(),scan=scenes(),pc=load_transport(),post=route() if signed else None,
               ids=[METER,BEFORE,SCAN,REPLAY,PAIR,FULL],sha=BIT)
    template=file(HERE/"panel_results.html").decode()
    need(template.count("@VERIFIED_DATA@")==1,"wrong template")
    text=json.dumps(datum,separators=(",",":"),allow_nan=False).replace("<","\\u003c")
    content=template.replace("@VERIFIED_DATA@",text)
    need(not re.search(r"(?i)https?://|[a-z]:[\\/](?:fpga|users)|(?:\d+\.){3}\d+",content),
         "no workstation-specific details")
    name="PG200_20261223"+("_routed" if signed else "_direct")+".html"
    dest=UI/name
    need(dest.resolve()==dest,"redirected destination")
    with tempfile.TemporaryDirectory(dir=UI) as td:
        out=Path(td)/"report.html"
        out.write_text(content,encoding="utf-8")
        out.replace(dest)
    print(name,dest.stat().st_size,digest(dest))


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--post-route",action="store_true")
    build(parser.parse_args().post_route)
