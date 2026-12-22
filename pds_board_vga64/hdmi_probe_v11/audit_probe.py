"""Audit the two-clock isolated image and PDS pin delay tables. Never programs a board."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import re


VIDEO = {f"{c}_out[{i}]" for c in "rgb" for i in range(8)} | {"de_out", "hs_out", "vs_out"}
CONTROL = {"clk", "rstn", "cam1_reset", "cam2_reset", "uart_tx", "rstn_out", "hd_sda", "hd_scl"}
PINS = VIDEO | CONTROL | {"pix_clk"}


def require(ok, message):
    if not ok:
        raise ValueError(message)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def external_delays(text, period, pixel="pixel"):
    """Separate extrema are a pessimistic envelope at package pins.

    The output register data sheet does not bound PCB delay, PLL jitter,
    receiver setup/hold, EDID or the TMDS cable. Do not certify a sink.
    """
    corners = {"FAST": {}, "SLOW": {}}
    for line in text.splitlines():
        row = line.split()
        if len(row) < 9 or row[0] != "clk_27m" or row[-1] != pixel:
            continue
        if row[1] not in VIDEO | {"pix_clk"}:
            continue
        high, _, corner, low, _, other = row[-7:-1]
        require(other == corner and corner in corners, "inconsistent output corner")
        require(row[1] not in corners[corner], "duplicate pin delay")
        hi, lo = float(high), float(low)
        require(hi >= lo, "reversed pin delay")
        corners[corner][row[1]] = (hi, lo)
    out = {}
    for corner, limits in corners.items():
        require(set(limits) == VIDEO | {"pix_clk"}, "missing video port")
        latest = max(limits[p][0] for p in VIDEO)
        earliest = min(limits[p][1] for p in VIDEO)
        clock_max, clock_min = limits["pix_clk"]
        out[corner] = dict(latest_data_ns=latest, earliest_data_ns=earliest,
                           latest_clock_ns=clock_max, earliest_clock_ns=clock_min,
                           pre_edge_budget_ns=round(period/2+clock_min-latest, 4),
                           post_edge_budget_ns=round(period/2+earliest-clock_max, 4))
    return out


def internal(text, full):
    require("Design Summary : All Constraints Met." in text, "internal timing failed")
    require(re.search(r"Timing analysis mode\s*:\s*multi corner", text), "single corner")
    rates = {}
    groups = {}
    group = None
    for line in text.splitlines():
        row = line.split()
        if len(row) == 8 and row[0] in {"clk_27m", "pixel"} and row[2] == row[4] == "MHz":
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
        elif group and row and row[0] in ("clk_27m", "pixel"):
            pairs = "/".join(row[:-4])
            slack, total, failed, count = row[-4:]
            require(float(slack) >= 0 and float(total) == 0 and int(failed) == 0 and int(count) > 0,
                    "negative timing row")
            require(pairs not in groups[group], "duplicate clock pair")
            groups[group][pairs] = float(slack)
    require(set(rates) == {"clk_27m", "pixel"} and len(groups) == 6, "incomplete timing")
    require(abs(rates["pixel"]["target_mhz"]-(148.5 if full else 74.25)) < .01
            and abs(rates["clk_27m"]["target_mhz"]-27.) < .01, "unexpected frequency")
    for name, paths in groups.items():
        expected = {"pixel", "clk_27m"} if name.startswith("Minimum") else {
            "clk_27m/clk_27m", "pixel/clk_27m", "pixel/pixel"}
        require(set(paths) == expected, "unverified paths " + name)
    return rates, groups


def current_sources(directory, full):
    source = Path(__file__).resolve().parent
    inputs = [source/f for f in ("probe_bus.v", "probe_pattern.v", "build.tcl")]
    inputs += [source.parent/"io_v8/ms7210_rom_v8.v", source.parent/"live_uart_dual/rtl/uart_tx_8n2.v"]
    for f in inputs:
        require(sha(f) == sha(directory/f.name), "RTL or build script changed: "+f.name)
    name = "hdmi_probe_v11.v"
    expected = (source/name).read_text(encoding="ascii")
    if full:
        expected = expected.replace("localparam integer FULL=0;", "localparam integer FULL=1;")
    require((directory/name).read_text(encoding="ascii").rstrip() == expected.rstrip(),
            "different probe revision")
    selected = []
    for line in (source.parent/"io_v8/io_v8.fdc").read_text().splitlines():
        match = re.match(r"define_attribute \{p:([^}]+)\}", line)
        if match and match.group(1) in PINS:
            selected.append(line)
    actual = (directory/"probe.fdc").read_text(encoding="ascii").splitlines()
    require(selected == actual[3:], "IO constraints changed")


def audit(directory):
    d = Path(directory).resolve(strict=True)
    saved = list(csv.DictReader((d/"hashes.csv").read_text(encoding="utf-8-sig").splitlines()))
    seen = set()
    for record in saved:
        source = Path(record["Path"]).resolve(strict=True)
        require(source.parent == d/"src" and record["Hash"].lower() == sha(source),
                "altered build source")
        seen.add(source.name)
    require(seen == {p.name for p in (d/"src").iterdir() if p.is_file()} and len(seen) == 7,
            "changed file list")
    top = (d/"src/hdmi_probe_v11.v").read_text(encoding="ascii")
    full = "localparam integer FULL=1;" in top
    require(full != ("localparam integer FULL=0;" in top), "unknown mode")
    current_sources(d/"src", full)
    log = (d/"build.log").read_text(encoding="utf-8", errors="replace")
    require("HDMI_PROBE_COMPLETE" in log and not re.search(r"^E:|Adm-40(?:88|96)", log, re.M),
            "PDS errors")
    work = d/"prj_tasks/pnr_1"
    rtr = work/"report_timing/hdmi_probe_v11.rtr"
    physical = work/"place_route/hdmi_probe_v11.ror"
    bit = work/"generate_bitstream/hdmi_probe_v11.sbit"
    pins = dict(re.findall(r"define_attribute \{p:([^}]+)\} \{PAP_IO_LOC\} \{(\w+)\}",
                           (d/"src/probe.fdc").read_text()))
    ports = {}
    for line in physical.read_text(errors="replace").splitlines():
        row = [s.strip() for s in line.split("|")]
        if len(row) > 5 and row[2] in ("output", "inout", "input"):
            ports[row[1]] = row[3]
    require(pins == ports and set(pins) == PINS and len(set(pins.values())) == 36,
            "routed package pin mismatch")
    require(pins["pix_clk"] == "T24" and pins["hd_scl"] == "K22" and pins["hd_sda"] == "K23",
            "unexpected HDMI control pins")
    text = rtr.read_text(errors="replace")
    rates, timing = internal(text, full)
    pads = external_delays(text, rates["pixel"]["period_ns"])
    require(min(min(v["pre_edge_budget_ns"], v["post_edge_budget_ns"])
                for v in pads.values()) > 0., "no positive pad envelope")
    require(bit.stat().st_size > 0, "empty bitstream")
    return dict(lines=1080 if full else 720, internal_only=True, pins_checked=len(ports),
                clocks=rates, slack_ns=timing, pin_envelope=pads,
                critical=sorted(set(re.findall(r"^C: ([\w-]+):", log, re.M))),
                bit_sha256=sha(bit), timing_sha256=sha(rtr), screen_verified=False)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("directory")
    print(json.dumps(audit(cli.parse_args().directory), indent=2))
