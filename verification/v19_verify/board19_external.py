"""Reconcile signed OSR routes with physical I/O timing obligations.

All numbers are picoseconds at the FPGA package. No programmer, board, NIC,
pad constraint, vendor project or prior evidence is written by this tool.
An optional per-pin timing envelope must be local and package-referenced.
GPIO, pull-ups, input threshold, PVT and receiver timing remain separate
system-level obligations even when a calculated margin is positive.
"""
import argparse
import json
from pathlib import Path
import re

import board19_gate as one
import board19_osr2_gate as two
import board19_management as bus
from board19_pins import OUT, check, raw, sha, create
import display_sta as sta

ROOT = Path(__file__).resolve().parents[2]
SPECS = {
    "OV5640_DataSheet.pdf":"c314bd8cbae376e1ea215b20501dcbe9ba86777d359ef7f1f2f9c807b41bf4d1",
    "MES2L676-200HP硬件使用手册_v1.2.pdf":"b045d4a3bb436a5ccd499d107081b4de0da26f84c19ff20bfe53e4c4d66d9e4c",
    "DOUBLE-DVP-OV5640-1113.pdf":"b306d0b407bff5975e975741422f09c5274bb2de7702d0d7bea7456827a7b592",
}
NON_DVP = {"hd_scl","hd_sda","i2c_sda[1]","i2c_sda[2]","key","mdio","rstn","uart_rx"}


def manual():
    # MES2L676-200HP rev 1.2, pages 25-27 and 35-36. No PCB timing is
    # inferred from package designators or the camera connector schematic.
    pins = dict(txc="G16",txctl="D20",mdc="A25",mdio="E21",rstn_out="G25",
                pix_clk="T24",de_out="N19",vs_out="R21",hs_out="R20",hd_scl="K22",hd_sda="K23")
    for name,ports in (("b_out","P19 P21 P20 M22 M21 N18 R22 T22"),
                       ("g_out","T25 P25 R25 P24 P23 N24 N23 N22"),
                       ("r_out","N21 L23 L22 L25 L24 K26 K25 P16"),
                       ("txd","E20 B21 C21 D21")):
        pins.update({f"{name}[{i}]":port for i,port in enumerate(ports.split())})
    check(len(pins)==39 and len(set(pins.values()))==39,"manual transcribed incorrectly")
    return pins


def package(d,route):
    refs = {name:sha(raw(ROOT/"docs/datasheets"/name)) for name in SPECS}
    check(refs==SPECS,"changed datasheet revision")
    fdc = raw(d/"src/io_v8.fdc")
    rows = re.findall(r"{p:([^}]+)} {PAP_IO_LOC} {(\w+)}",fdc.decode("ascii"))
    pins = dict(rows)
    check(len(pins)==len(set(pins.values()))==len(rows)==80,"missing or aliased pad")
    check(all(pins[p]==loc for p,loc in manual().items()),"HDMI or LAN pin differs from manual")
    dvp = [p for ports in sta.DVP.values() for p in ports]
    check(len(dvp)==20 and set(route["unconstrained"])==NON_DVP | set(dvp),
          "uncovered endpoint set changed")
    check(b"always @(posedge pclk)" in raw(d/"src/camera_lines_v9.v") and
          all(route["clocks"][c+"_pclk"]["period"]==12.755 for c in sta.DVP),
          "changed sample edge or camera timing")
    return pins


def output(data,clk,corner):
    row = data["clocks"][clk][corner]
    is_video = clk=="pix74"
    clock,lanes = ("pix_clk",sta.RGB) if is_video else ("txc",sta.RGMII)
    ports = row["per_port"]
    check(set(ports)==set(lanes)|{clock},"incomplete output timing")
    c = ports[clock]
    out = {}
    for name in lanes:
        p = ports[name]
        low = p["max_ps"]-c["min_ps"]
        high = row["ui_ps"]+p["min_ps"]-c["max_ps"]
        out[name] = dict(**p,lower_exclusive_ps=low,upper_exclusive_ps=high)
    left = max(lanes,key=lambda p:out[p]["lower_exclusive_ps"])
    right = min(lanes,key=lambda p:out[p]["upper_exclusive_ps"])
    low,high = out[left]["lower_exclusive_ps"],out[right]["upper_exclusive_ps"]
    check(low==row["offset_min_exclusive_ps"] and high==row["offset_max_exclusive_ps"],
          "per-port timing disagrees with vendor summary")
    # Conditional only. A forwarded HDMI rising edge is centered IF the
    # receiver samples rising. TXC needs the PHY delay enabled and verified.
    sample = row["ui_ps"]/2
    return dict(clock=c,ui_ps=row["ui_ps"],per_pin=out,latest=left,earliest=right,
                lower_exclusive_ps=low,upper_exclusive_ps=high,
                if_centered_before_ps=sample-low,if_centered_after_ps=high-sample)


def management(timing,c):
    tx = sta.rows(timing,"Output Ports Clock-to-out")
    rx = sta.rows(timing,"Input Ports Setup/Hold")
    high,low = tx["clk_27m","mdc",c][:2]
    last,first = tx["clk_27m","mdio",c][:2]
    setup,hold = rx["clk_27m","mdio",c][:2]
    # phy_v8 shifts on clock 14, and reads the previous bit on clock 28
    # before MDC propagates to the PHY. The old bit is guaranteed until
    # the *next* 0..60 ns launch. Never substitute half a period for hold.
    half = 14*37_037
    spec = bus.MDIO_PS
    slack = dict(high=half-(high-low)-spec["high"],
                 low=half-(high-low)-spec["low"],
                 period=2*half-(high-low)-spec["period"],
                 write_setup=half+low-last-spec["write_setup"],
                 write_hold=half+first-high-spec["write_hold"],
                 read_setup=2*half-high-spec["valid_max"]-setup,
                 read_hold=low+spec["valid_min"]-hold)
    return dict(mdc_ps=[low,high],mdio_ps=[first,last],rx_setup_ps=setup,rx_hold_ps=hold,
                before_board_and_uncertainty_ps=slack)


def envelope(name):
    d = bus.staged(name)
    gate = two if name.startswith("osr2_") else one
    sig = gate.inspect(name)
    record = raw(gate.home(d)/"qualification.json")
    check(sig["receipt"]==sha(record) and sig["internal_pass"] and sig["external_pass"] is None,
          "unqualified or changed route")
    report = json.loads(record)
    routed = report["sta"]
    pin = package(d,routed)
    controls = raw(bus.pin_report(d)/"control.json")
    ctl = json.loads(controls)
    check(ctl["source"]==bus.SOURCE and ctl["checker"]==sha(raw(Path(bus.__file__))) and
          len(ctl["sccb"])==64 and len(ctl["mdio"])==4 and ctl["run"]==name and
          ctl["mdio_limits_ps"]==bus.MDIO_PS and ctl["sccb_limits_ps"]==bus.SCCB_PS and
          ctl["rejected_mdio_ns"]==1100 and ctl["external_pass"] is None,
          "digital bus evidence incomplete")
    check(routed["clocks"]["clk_27m"]["period"]==37.037,"MDC source period")
    timing = sta.read(d/one.REPORT)
    z = sta.extract(timing,{"clocks":routed["clocks"]})
    outputs = {k:{c:output(z,k,c) for c in sta.CORNERS} for k in ("pix74","mac125")}
    dvp,need = {},{}
    for eye,lanes in sta.DVP.items():
        for p in lanes:
            bounds = {c:z["dvp"][eye][c]["per_port"][p] for c in sta.CORNERS}
            dvp[p] = dict(ball=pin[p],clock=eye+"_pclk",corners=bounds,
                          setup_ps=max(r["setup_ps"] for r in bounds.values()),
                          hold_ps=max(r["hold_ps"] for r in bounds.values()))
        need[eye] = {k:max(dvp[p][k] for p in lanes) for k in ("setup_ps","hold_ps")}
    return dict(run=name,qualification=sig["receipt"],bit_sha256=sig["sha"],manual=manual(),
                specs=SPECS,sta_unconstrained=routed["unconstrained"],dvp=dvp,worst=need,
                outputs=outputs,mdio={c:management(timing,c) for c in sta.CORNERS},
                controls=sha(controls),sccb_digital_min_ps=ctl["minima_ps"],period_ps=12755,
                checker=sha(raw(Path(__file__))),physical_measurement=False,external_pass=None)


def form(result):
    # before/after are guaranteed contiguous windows around the *same*
    # PCLK rising edge, including both polarities and all required corners.
    return dict(run=result["run"],bit_sha256=result["bit_sha256"],time_unit="ps",
                period=result["period_ps"],reference="FPGA package",edge="rising",
                source_sha256=None,reviewed_all_corners=False,
                pins={name:dict(ball=pin["ball"],clock=pin["clock"],
                                before=None,after=None,uncertainty=None)
                      for name,pin in result["dvp"].items()})


def limits(result,entered,reference):
    header = form(result)
    pins = header.pop("pins")
    header.update(source_sha256=sha(reference),reviewed_all_corners=True)
    check(len(reference)>0 and set(entered)==set(header)|{"pins"} and
          all(entered[k]==v for k,v in header.items()) and entered["reviewed_all_corners"] is True,
          "wrong timing origin, units, route or trace")
    check(set(entered["pins"])==set(pins),"missing or unexpected DVP pin")
    timings = {}
    for name,pin in entered["pins"].items():
        want = pins[name]
        check(set(pin)==set(want) and all(pin[k]==want[k] for k in ("ball","clock")),
              "mismatched pin or PCLK")
        pre,post,jitter = (pin[k] for k in ("before","after","uncertainty"))
        check(all(type(i) is int and i>0 for i in (pre,post,jitter)) and
              pre+post<=result["period_ps"] and jitter<min(pre,post),
              "invalid stable window "+name)
        # The preceding and following transitions refer to consecutive
        # rising PCLK edges. Combined budget is subtracted on each side.
        local = result["dvp"][name]
        timings[name] = dict(input_min_ps=post-jitter,input_max_ps=result["period_ps"]-pre+jitter,
                             setup_remaining_ps=pre-jitter-local["setup_ps"],
                             hold_remaining_ps=post-jitter-local["hold_ps"])
    return dict(per_pin=timings,
                sufficient_given_inputs=all(min(r["setup_remaining_ps"],r["hold_remaining_ps"])>0
                                            for r in timings.values()),
                checked_source_sha256=sha(reference),external_pass=None,applied=False)


def dump(info):
    return json.dumps(info,sort_keys=True,indent=2,allow_nan=False).encode("ascii")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("run")
    p.add_argument("--seal",action="store_true")
    p.add_argument("--review",metavar="BASENAME",
                   help="Review BASENAME.json and BASENAME.bin within the route's external directory")
    opt = p.parse_args()
    result = envelope(opt.run)
    folder = OUT/("board19_external_"+result["run"])
    check(folder.resolve()==folder,"indirect timing path")
    if opt.seal:
        folder.mkdir()
        create(folder/"route.json",dump(result))
        create(folder/"template.json",dump(form(result)))
    check(raw(folder/"route.json")==dump(result) and
          raw(folder/"template.json")==dump(form(result)),"stale timing receipt")
    if opt.review:
        check(re.fullmatch(r"measurement_[A-Za-z0-9_]{1,64}",opt.review),"trace basename")
        entered = json.loads(raw(folder/(opt.review+".json")))
        record = limits(result,entered,raw(folder/(opt.review+".bin")))
        print(dump(record).decode())
        check(record["sufficient_given_inputs"],"insufficient pin timing margin")
    else:
        data = {k:{v:min(row[v] for row in ports.values()) for v in
                   ("if_centered_before_ps","if_centered_after_ps")}
                for k,ports in result["outputs"].items()}
        mdio = min(r["before_board_and_uncertainty_ps"]["read_hold"] for r in result["mdio"].values())
        print(dict(run=opt.run,receipt=sha(dump(result)),worst=result["worst"],conditional=data,
                   mdio_read_hold_ps=mdio,external_pass=None))


if __name__=="__main__":
    main()
