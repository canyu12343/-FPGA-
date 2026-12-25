"""Offline release checks for the two-eye 720p bench image. Never reads cameras."""
import argparse
import csv
import json
from pathlib import Path
import re
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent/"hdmi_probe_v11"))
from audit_probe import VIDEO, PINS as PROBE, sha, require, external_delays

PINS = (PROBE | {"uart_rx"} | {f"cam{eye}_{part}" for eye in (1,2)
         for part in ["pclk", "vsync", "href", *[f"data[{n}]" for n in range(8)]]}
         | {f"i2c_s{kind}[{eye}]" for kind in ("cl","da") for eye in (1,2)})
RATES = {"clk_27m":27., "cam1_pclk":56., "cam2_pclk":56., "pixel":74.25}
SLOW = VIDEO - {"vs_out"}
TOP = "hdmi_live_v15"
RUN = r"hdmi_live_\d{8}_\d{6}_\d{6}"


def internal(text,expected_rates=RATES):
    require("Design Summary : All Constraints Met." in text, "internal timing failed")
    require(re.search(r"Timing analysis mode\s*:\s*multi corner", text), "single corner")
    rates = {}
    groups = {}
    group = None
    for line in text.splitlines():
        row = line.split()
        if len(row) == 8 and row[0] in expected_rates and row[2] == row[4] == "MHz":
            rates[row[0]] = dict(target_mhz=float(row[1]), fmax_mhz=float(row[3]),
                                 period_ns=float(row[5]), slack_ns=float(row[7]))
        if "Summary(" in line:
            group = None
            match = re.fullmatch(r"(Setup|Hold|Minimum Pulse Width) Summary\((Slow|Fast) Corner\):",
                                 line.strip())
            if match:
                group = "/".join(match.groups())
                require(group not in groups, "repeated summary")
                groups[group] = {}
        elif line.strip() == "Slow Corner":
            break
        elif group and row and row[0] in expected_rates:
            pairs = "/".join(row[:-4])
            slack, total, failed, count = row[-4:]
            require(float(slack) >= 0 and float(total) == 0 and int(failed) == 0 and int(count) > 0,
                    "negative timing row")
            require(pairs not in groups[group], "duplicate clock pair")
            groups[group][pairs] = float(slack)
    require(set(rates)==set(expected_rates) and len(groups)==6, "missing timing groups")
    for clk, value in expected_rates.items():
        require(abs(rates[clk]["target_mhz"]-value)<.01, "unexpected clock")
    for group, paths in groups.items():
        expected = set(expected_rates) if group.startswith("Minimum") else {f"{k}/{k}" for k in expected_rates}
        require(set(paths)==expected, "unexpected coverage "+group+" "+str(paths))
    return rates, groups


def check_sources(directory):
    here = [HERE/p for p in ("build.tcl","hdmi_live_v15.v","live_eye_v15.v",
                               "live_report.v","live_scan.v")]
    here += [HERE.parent/p for p in ("hdmi_probe_v11/probe_bus.v","io_v8/ms7210_rom_v8.v",
             "live_uart_dual/rtl/uart_tx_8n2.v","live_uart_dual/rtl/ov5640_init_rom_v4.v")]
    for f in here:
        require(sha(f)==sha(directory/f.name), "stale build "+f.name)
    for name, digest in {
        "ov5640_dual_init_sync.v":"8dff87cbf80b137540f7ad15438a8b587d830a3344e2dd18f11936b23b205484",
        "i2c_master.v":"f79bfb80f64027131ea8c7a0c4b735ad86a64c8396882ca16cf24ccf5ec63306"}.items():
        require(sha(directory/name)==digest,"camera release mismatch")
    actual=(directory/"probe.fdc").read_text(encoding="ascii").splitlines()
    selected=[]
    for line in (HERE.parent/"io_v8/io_v8.fdc").read_text().splitlines():
        m=re.match(r"define_attribute \{p:([^}]+)\}",line)
        if m and m[1] in PINS:
            if m[1] in SLOW and "PAP_IO_SLEW" in line:
                line=line.replace("{FAST}","{SLOW}")
            selected.append(line)
    require(len(SLOW)==26 and len(PINS)==63 and selected==actual[8:], "pin constraint drift")
    header=[s.strip()[1:-1] for s in (HERE/"build.ps1").read_text().splitlines()
            if s.strip().startswith(("'set_","'create_"))]
    require(len(header)==8 and actual[:8]==header, "changed timing constraints")


def audit(directory):
    d = Path(directory).resolve(strict=True)
    require(d.parent == HERE.parents[2]/".sim_out/v11" and re.fullmatch(RUN,d.name),"unrecognized run")
    saved = list(csv.DictReader((d/"hashes.csv").read_text(encoding="utf-8-sig").splitlines()))
    seen = set()
    for record in saved:
        source = Path(record["Path"]).resolve(strict=True)
        require(source.parent == d/"src" and record["Hash"].lower() == sha(source),
                "altered build source")
        seen.add(source.name)
    require(seen == {p.name for p in (d/"src").iterdir() if p.is_file()} and len(seen) == 12,
            "changed file list")
    check_sources(d/"src")
    return check_route(d)


def check_route(d,expected_rates=RATES):
    """Shared internal timing and physical pin gate after the caller checks the source set."""
    log = (d/"build.log").read_text(encoding="utf-8", errors="replace")
    require("HDMI_LIVE_COMPLETE" in log and not re.search(r"^E:|Adm-40(?:88|96)", log, re.M),
            "PDS errors")
    work = d/"prj_tasks/pnr_1"
    rtr = work/"report_timing/hdmi_live_v15.rtr"
    physical = work/"place_route/hdmi_live_v15.ror"
    bit = work/"generate_bitstream/hdmi_live_v15.sbit"
    pins = dict(re.findall(r"define_attribute \{p:([^}]+)\} \{PAP_IO_LOC\} \{(\w+)\}",
                           (d/"src/probe.fdc").read_text()))
    ports = {}
    for line in physical.read_text(errors="replace").splitlines():
        row = [s.strip() for s in line.split("|")]
        if len(row) > 5 and row[2] in ("output", "inout", "input"):
            require(row[1] not in ports, "duplicate port")
            ports[row[1]] = row[3]
            if row[1] in VIDEO | {"pix_clk"}:
                require(row[5:8]==["3.3","LVCMOS33","8"] and
                        row[9]==("SLOW" if row[1] in SLOW else "FAST"),
                        "unexpected routed drive or slew "+row[1])
    require(pins == ports and set(pins) == PINS and len(set(pins.values())) == 63,
            "routed package pin mismatch")
    require(pins["pix_clk"] == "T24" and pins["hd_scl"] == "K22" and pins["hd_sda"] == "K23",
            "unexpected HDMI control pins")
    pad_report=work/"place_route/hdmi_live_v15_prr_route_optimize.prt"
    actual={}
    for line in pad_report.read_text(errors="replace").splitlines():
        values=line.split("|")
        if len(values)==7 and values[4] in PINS:
            require(values[4] not in actual and values[6]=="YES", "pin not fixed")
            actual[values[4]]=values[0]
    require(pins==actual,"final package pin mismatch")
    text = rtr.read_text(errors="replace")
    rates, timing = internal(text,expected_rates)
    pads = external_delays(text, rates["pixel"]["period_ns"])
    require(min(min(v["pre_edge_budget_ns"], v["post_edge_budget_ns"])
                for v in pads.values()) > 1., "no positive pad envelope")
    require(bit.stat().st_size > 0, "empty bitstream")
    return dict(lines=720, run=d.name, file=str(bit), internal_only=True, pins_checked=len(ports),
                clocks=rates, slack_ns=timing, pin_envelope=pads,
                critical=sorted(set(re.findall(r"^C: ([\w-]+):", log, re.M))),
                bit_sha256=sha(bit), timing_sha256=sha(rtr), screen_verified=False)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("directory")
    print(json.dumps(audit(cli.parse_args().directory), indent=2))
