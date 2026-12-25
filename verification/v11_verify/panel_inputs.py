"""Camera port aperture from the PDS post-route IO datasheet.

This is a conditional FPGA-side budget only. An unknown sensor launch edge,
output delay or PCB skew cannot be inferred from a positive internal WNS.
"""
import json
import re
import argparse
from pathlib import Path

ROOT=Path(__file__).resolve().parents[2]
EYES=("cam1","cam2")
SIGNALS=("href","vsync")+tuple(f"data[{i}]" for i in range(8))
PATTERN=re.compile(
    r"^[ \t]*(cam[12])_pclk\s+(cam[12])_(href|vsync|data\[\d\])"
    r"\s+([-\d.]+)\s+\(r\)\s+(SLOW|FAST)\s+([-\d.]+)\s+\(r\)\s+(SLOW|FAST)[ \t]*$",re.M)


def analyze(text):
    if text.count("Input Ports Setup/Hold")!=1:raise ValueError("input datasheet missing")
    table=text.split("Input Ports Setup/Hold")[-1]
    result={}
    for eye in EYES:
        matches=re.findall(r"^[ \t]*"+eye+r"_pclk\s+[\d.]+\s+MHz\s+[\d.]+\s+MHz\s+([\d.]+)\s+",text,re.M)
        if len(matches)!=1:raise ValueError("camera clock not uniquely specified")
        period=float(matches[0])
        fields={}
        for src,dst,tag,su,c1,ho,c2 in PATTERN.findall(table):
            if src!=eye:continue
            if src!=dst or c1!=c2 or (tag,c1) in fields:raise ValueError("inconsistent pin coverage")
            fields[tag,c1]=(float(su),float(ho))
        if set(fields)!={(key,c) for key in SIGNALS for c in ("FAST","SLOW")}:
            raise ValueError("camera timing is incomplete")
        suu,sut,suc=max((v[0],k,c) for (k,c),v in fields.items())
        hou,hot,hoc=max((v[1],k,c) for (k,c),v in fields.items())
        result[eye]=dict(period_ns=period,setup_ns=suu,setup_pin=sut,setup_corner=suc,
                         hold_ns=hou,hold_pin=hot,hold_corner=hoc,
                         half_period_before_ns=round(period/2-suu,4),
                         half_period_after_ns=round(period/2-hou,4))
    return dict(cameras=result,external_signoff=False,
                assumption="Hypothetical opposite edge, zero external delay, zero skew")


def report(name):
    if re.fullmatch(r"hdmi_(pair|live)_\d{8}_\d{6}_\d{6}",name):
        pool,top="v11","hdmi_live_v15"
    elif re.fullmatch(r"guard(30|42)_\d{8}_\d{6}_\d{6}_s[123]",name):
        pool,top="pds_v10","contest_board_v9"
    else:raise ValueError("invalid name")
    path=ROOT/".sim_out"/pool/name/"prj_tasks/pnr_1/report_timing"/(top+".rtr")
    if path.resolve(strict=True)!=path:raise ValueError("redirected file")
    return analyze(path.read_text(encoding="utf-8",errors="replace"))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("name",nargs="+")
    for name in p.parse_args().name:print(name,json.dumps(report(name)))
