"""Read-only V19 OSR1 preflight plus an explicit offline receipt writer.

qualify(run) never programs hardware. The caller supplies the freshly
identified adapter as PG200_LOCAL_IP and PG200_LOCAL_MAC. A matched,
previously sealed build still requires a fresh evidence audit. Off-chip
sampling, field FPS, and monitor behavior remain unverified by this gate.
"""
import argparse
from ipaddress import IPv4Address
import json
import os
from pathlib import Path
import re
import subprocess
import tempfile

import board19_packets as packets
import board19_io as io
import board19_profile as profile
from board19_pins import home, raw, sha, check, create, run_path
from stage_osr import verify, CORE, BASE
from test_mac import verify_test, wire
from optical_gate import queue
import hdmi_guard_sta as timing
import panel_pll_probe as probe
from screen_gate import check_video
from cloud_postroute import module


PARENT = profile.PARENT
ROUTE = "4127c1d25d8d8e31592a3afe05bb44e9e2f7ff95713857b799d1e70a54599968"
PARENT_BIT = "85bb653bd7c54e482de709b1ce0621eabfe5c855a3bf45a43eb5cf7fff43a1bd"
STUBS = "8e3b2b94f9a1e6887ec47a0e7d6e89b9103570556cfb5eb3d570abccc5860755"
TOP = "contest_board_v9"
PNR = Path("prj_tasks/pnr_1")
SYN = Path("prj_tasks/syn_1/synthesize")
BIT = PNR/"generate_bitstream"/(TOP+".sbit")
REPORT = PNR/"report_timing"/(TOP+".rtr")
ROUTED = PNR/"place_route"/(TOP+".ror")
SUMMARY = SYN/(TOP+".snr")
VM = SYN/(TOP+"_syn.vm")
PINS = ROUTED.with_name(TOP+"_prr_route_optimize.prt")
BGR = BIT.with_suffix(".bgr")
STA_FILES = (REPORT, ROUTED, SUMMARY, VM, PINS, Path("src/io_v8.fdc"),
             Path("build.log"), Path("status.log"))


def parent():
    prior = json.loads(packets.pinned(PARENT/"detail_route.json", ROUTE))
    check(prior["run"] == BASE and prior["internal_pass"] and prior["external_pass"] is None
          and prior["implementation"]["clocks"]["sites"] == probe.SITE
          and prior["implementation"]["inputs"] == profile.PROFILE
          and prior["sha"] == PARENT_BIT and sha(raw(PARENT/BIT)) == PARENT_BIT,
          "wrong panel implementation or reference image")
    table = prior["sta"]["files"]
    check(set(table) == {p.as_posix() for p in STA_FILES}, "incomplete V17 timing manifest")
    for f, digest in table.items():
        packets.pinned(PARENT/f, digest)
    return prior


def match_endpoint(d, ip, mac):
    wrapper = raw(d/"src"/CORE).decode("ascii")
    data, = re.findall(r"PREFIX\(400'h([0-9a-f]{100})\)", wrapper)
    p = bytes.fromhex(data)
    check(len(mac) == 6 and any(mac) and not mac[0] & 1 and p[8:14] == mac
          and p[14:22] == bytes.fromhex("024f535600020800")
          and p[34:38] == IPv4Address(wire.SOURCE[0]).packed
          and p[38:42] == IPv4Address(ip).packed and p == raw(d/"packet/wire.bin")[:50],
          "direct adapter does not match the sealed destination")


def require_endpoint(d):
    text = os.environ.get("PG200_LOCAL_MAC", "").replace("-", "").replace(":", "")
    ip = os.environ.get("PG200_LOCAL_IP", "")
    check(ip and re.fullmatch("[0-9a-fA-F]{12}", text), "direct adapter environment missing")
    match_endpoint(d, ip, bytes.fromhex(text))


def elaborate(d, fixture=home):
    """Compile all real modules. Only the vendor primitives are stubbed here."""
    stubs = PARENT/"stubs.v"
    packets.pinned(stubs, STUBS)
    oss = io.link.OSS
    env = dict(os.environ, PATH=os.pathsep.join([str(oss/"bin"), str(oss/"lib"), os.environ["PATH"]]))
    src = d/"src"
    files = sorted(src.glob("*.v"))
    check(len(files) == (62 if d.name.startswith("osr2_") else 61), "missing full board source")
    cmd = [oss/"bin/iverilog.exe", "-g2012", "-tnull", "-I", src, "-s", TOP, stubs, *files]
    with tempfile.TemporaryDirectory(dir=fixture(d)) as wd:
        result = subprocess.run(cmd, cwd=wd, env=env, stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT, timeout=180)
    if result.returncode or re.search(b"error|unknown module|dangling|expects|pruning|padding|too (many|few)",
                                      result.stdout, re.I):
        raise RuntimeError(result.stdout[-800:])
    return dict(rtl=len(files), stubs=STUBS, diagnostics=sha(result.stdout))


def package(d, fdc, ror):
    assigned = re.findall(r"\{p:([^}]+)\} \{PAP_IO_LOC\} \{(\w+)\}", fdc)
    pins = dict(assigned)
    check(len(assigned) == len(pins) == len(set(pins.values())) == 80, "duplicate pin")
    rows = [r.split("|") for r in timing.read(d/PINS).splitlines()]
    actual = [(r[4], r[0]) for r in rows if len(r) >= 7 and r[4]]
    check(len(actual) == 80 and dict(actual) == pins, "pin assignments differ from the routed package")

    def extract(text):
        rows = [[v.strip() for v in line.split("|")] for line in text.splitlines() if line.startswith("|")]
        io_rows = [(r[1], r[2:]) for r in rows if len(r) > 15 and r[1] in pins]
        check(len(io_rows) == 80 and {n: data[1] for n, data in io_rows} == pins, "routed pin table")
        return dict(io_rows)
    candidate = extract(ror)
    check(candidate == extract(timing.read(PARENT/ROUTED)), "IO voltage, drive, slew or termination changed")
    return dict(ports=len(candidate), table_sha=sha(json.dumps(candidate, sort_keys=True).encode("ascii")))


def pads(net):
    video = timing.registered_bus(net)
    eth = dict(nt_txc=("1'b1", "1'b0"), nt_txctl=("tx_oe_guard", "tx_oe_guard"))
    eth.update({f"nt_txd[{i}]": (f"tx_bus_guard[{i}]", f"tx_bus_guard[{i+4}]") for i in range(4)})
    cells = re.findall(r"^\s*GTP_ODDR_E1\s+[^;]+;", net, re.M)
    check(len(cells) == len(video)+len(eth) == 34, "unexpected DDR pin count")
    seen = set()
    for row in cells:
        ports = re.findall(r"\.(Q|D0|D1|CE|RS|CLK)\s*\(([^)]+)\)", row)
        pin = dict(ports).get("Q")
        if pin not in eth:
            continue
        valid = dict(Q=pin, CE="1'b1", RS="1'b0", CLK="tx", D0=eth[pin][0], D1=eth[pin][1])
        check(len(ports) == 6 and dict(ports) == valid and pin not in seen and
              '.ODDR_MODE("SAME_EDGE")' in row, "wrong RGMII nibble, gate or edge")
        seen.add(pin)
    check(seen == set(eth), "RGMII pads missing")
    # DRC-2024 applies only to the unbonded lane zero. Both camera lanes
    # must retain their independent low-only drivers after synthesis.
    targets = {f"i2c_{signal}[{lane}]":f"\\u_init/u_i2c/{signal}_tri_enable_{lane}_inv"
               for lane in (1, 2) for signal in ("scl", "sda")}
    cameras = {}
    for row in re.findall(r"GTP_IOBUF\s+[^;]+;", net):
        pins = dict(re.findall(r"\.(IO|I|O|T)\s*\(([^)]+)\)", row))
        name = pins.get("IO", "")
        if name not in targets:
            continue
        check(name not in cameras and pins["I"] == "1'b0" and pins["T"].strip() == targets[name]
              and pins["O"].strip() and pins["O"] not in cameras.values(), "SCCB pad changed")
        cameras[name] = pins["O"]
    check(set(cameras) == set(targets), "missing camera IOBUF")
    return dict(video=len(video), network=len(eth), sccb=sorted(cameras))


def asynchronous(report):
    results = {}
    for mode in ("Recovery", "Removal"):
        for corner in ("Slow", "Fast"):
            key = f"{mode} Summary({corner} Corner):"
            check(report.count(key) == 1, "missing "+key)
            block = report.split(key)[1].split("====", 1)[0]
            rows = re.findall(r"^ *(\w+)\s+(\w+)\s+([+\d.-]+)\s+([+\d.-]+)\s+(\d+)\s+(\d+)\s*$", block, re.M)
            check(len(rows) == 2 and {r[0] for r in rows} == {"cam1_pclk", "cam2_pclk"},
                  "missing asynchronous reset endpoints")
            for a, b, slack, total, violations, n in rows:
                check(a == b and float(slack) >= 0 and not float(total) and not int(violations)
                      and int(n) > 0, "failed recovery or removal")
                results[f"{a} {corner} {mode}"] = dict(ns=float(slack), n=int(n))
    return results


def panel(log, summary, routed):
    stamps = re.findall(r"^DIRECT_HDMI_PROFILE_V1 .*?$", log, re.M)
    check(stamps == [profile.STAMP], "missing panel constraint stamp")
    rows = [[v.strip() for v in line.split("|")] for line in summary.splitlines() if line.startswith("|")]
    logic = {}
    for table in probe.ROM_NAMES:
        row, = (r for r in rows if len(r) > 7 and r[1].endswith("("+table+")"))
        lut, ff, lutm, apm, drm = map(float, row[2:7])
        check(lut > 0 and ff > 0 and lutm == apm == drm == 0, "panel table in block RAM")
        logic[table] = dict(lut=lut, ff=ff, drm=drm)
    routed_clocks = probe.clocks(routed)
    check(routed_clocks["sites"] == probe.SITE, "video PLL or clock source moved")
    return dict(rom=logic, clocks=routed_clocks)


def placed_xyz(d, routed):
    if d.name.startswith("osr1_"):
        return module(d/ROUTED)
    check(d.name.startswith("osr2_"), "unknown transmitter")
    rows = [s.strip().split("|") for s in routed.splitlines() if "cloud(osr2_xyz10_v19)" in s]
    check(len(rows) == 1 and rows[0][1].strip() == "+ cloud(osr2_xyz10_v19)", "missing XYZ10 block")
    lut, ff, lutm, apm, drm = map(int, rows[0][2:7])
    check(lut > 0 and ff > 0 and lutm == drm == 0 and apm > 0, "invalid XYZ10 implementation")
    return dict(lut=lut, ff=ff, lutm=lutm, apm=apm, drm=drm, sha=sha(raw(d/ROUTED)))


def implementation(d, previous):
    paths = [d/p for p in (*STA_FILES, BGR, BIT)] + [d/"compiler.err"]
    check(all(f.resolve(strict=True) == f for f in paths), "redirected implementation report")
    log, status = timing.read(d/"build.log"), timing.read(d/"status.log")
    check(re.findall(r"^GBE_V9_PLACE_SEED (\d+)\s*$", log, re.M) == [d.name[-1]]
          and re.findall(r"^GBE_V9_COMPLETE\s*$", log, re.M)
          and not re.search(r"^E:|Adm-4096", log, re.M)
          and len(status.splitlines()) == 2 and status.splitlines()[0].endswith(" START "+d.name)
          and status.splitlines()[-1].endswith(" DONE "+d.name), "incomplete build or wrong seed")
    image = d/BIT
    text = timing.read(d/BGR)
    check("version 2025.2 " in text and "Generating Programming File done." in text and
          f'The bitstream file is "{image.as_posix()}"' in text and image.stat().st_size > 10000
          and image.stat().st_size == (PARENT/BIT).stat().st_size
          and all(p.stat().st_mtime_ns < image.stat().st_mtime_ns for p in (
              *(d/"src").iterdir(), *(d/profile.NAME).iterdir(), d/"assembly.json", d/REPORT, d/ROUTED)),
          "artifact path, generation or timestamps differ")
    rtr, ror, snr = map(timing.read, (d/REPORT, d/ROUTED, d/SUMMARY))
    check(all(s in rtr for s in ("version 2025.2 ", "PG2L200H", "FBB676", "Speed Grade  : -6", TOP,
                                  "Timing Models: Production", "All Constraints Met")), "device or timing")
    fdc = timing.read(d/"src/io_v8.fdc")
    rates = dict(timing.RATE, cam1_pclk=1000/12.755, cam2_pclk=1000/12.755)
    clocks, resources, met = timing.sta(rtr, ror, timing.CLOCKS, rates)
    worst = timing.worst(rtr)
    check(met and sum(len(c["checks"]) for c in clocks.values()) == 30 and
          all(abs(worst[k]["slack"]-clocks[k]["wns"]) <= .0011 for k in timing.CLOCKS), "failed clock checks")
    check(resources["lut"] <= 119850 and resources["lutm"] == 0 and resources["grid"] <= 332
          and 363 <= resources["apm"] <= 518, "resource limit")
    block = d.name.partition("_")[0]
    check(block in ("osr1","osr2") and ror.count("mac/tx("+block+"_mac_v19)") == 1, "wrong transmitter")
    layout = panel(log, snr, ror)
    pins = package(d, fdc, ror)
    cells = pads(timing.read(d/VM))
    gray = queue(d)
    check(gray["count"] == 24, "missing Gray synchronizers")
    warnings = [s for s in log.splitlines() if re.match(r"^(?:E:|C: DRC-|W: Adm-40(?:88|96))", s)]
    check("Adm-4096" not in snr and all(s.startswith("C: DRC-2024:") and "u_init/u_i2c/sda_tri[0]" in s and
          "i2c_master.v" in s for s in warnings), "unreviewed DRC or unsupported memory")
    unknown = sorted(set(re.findall(r"Timing-4086: Port '([^']+)'", log)))
    delays = {k: len(re.findall("^"+k+r"\s", fdc, re.M)) for k in ("set_input_delay", "set_output_delay")}
    check(len(unknown) == 28 and unknown == previous["sta"]["unconstrained"]
          and delays == previous["sta"]["delays"], "external timing scope changed")
    budget = timing.extract(rtr, dict(clocks=clocks))["summary"]
    check(min(budget["video_if_rising_before_ps"], budget["video_if_rising_after_ps"]) > 0 and
          budget["rgmii_required_delay_above_ps"] < budget["rgmii_required_delay_below_ps"],
          "no conditional clock window")
    return dict(internal_pass=True, external_pass=None, seed=int(d.name[-1]), clocks=clocks, worst=worst,
                resets=asynchronous(rtr), resources=resources, pin_table=pins, layout=layout, ddr=cells, gray=gray,
                xyz=placed_xyz(d, ror), review=warnings, unconstrained=unknown, delays=delays,
                windows_ps=budget, video=check_video(d),
                hashes={p.relative_to(d).as_posix():sha(raw(p)) for p in paths})


def audit(d):
    design = verify(d)
    previous = parent()
    bound = profile.validate(d)
    packet = verify_test(d)
    checked = io.verify(d)
    sta = implementation(d, previous)
    whole = elaborate(d)
    frame, full = packets.verify(d)
    check(verify(d) == design and io.verify(d) == checked and verify_test(d) == packet
          and frame["complete"] == 34 and frame["bad_lines"] == 6 and
          sha(raw(d/BIT)) == sta["hashes"][BIT.as_posix()] != PARENT_BIT, "changed while verifying")
    report = dict(run=d.name, source=sha(raw(d/"assembly.json")), parent=ROUTE, sta=sta, profile=bound,
                  elab=whole, io=checked, mac=packet, trace=full, rate=frame["clock_hz"], scans=frame["scans"],
                  accepted=frame["complete"], rejected=frame["bad_lines"], packets=frame["packets"],
                  bit=(d/BIT).as_posix(), sha=sta["hashes"][BIT.as_posix()], programmed=False, physical=False,
                  screen_verified=False, measurement_verified=False, external_pass=None,
                  script=sha(raw(Path(__file__))))
    return json.dumps(report, sort_keys=True, indent=2, allow_nan=False).encode("utf-8")


def answer(d, body):
    report = json.loads(body)
    sta = report["sta"]
    return dict(run=d.name, bit=report["bit"], sha=report["sha"], receipt=sha(body), protocol="OSR1",
                internal_pass=sta["internal_pass"], external_pass=None, external_ports=len(sta["unconstrained"]),
                programmed=False, screen_verified=False, verified_on_board=False,
                accepted=report["accepted"], rejected=report["rejected"], scans=report["scans"],
                simulated_fps=report["rate"], resources=sta["resources"],
                wns={k:v["wns"] for k, v in sta["clocks"].items()})


def inspect(run, seal=False):
    d = run_path(run)
    result = audit(d)
    if seal:
        create(home(d)/"qualification.json", result)
    return dict(answer(d, result), adapter_checked=False, offline_only=True)


def qualify(run):
    """Return a fresh, sealed, endpoint-matched SRAM candidate. Never load it."""
    d = run_path(run)
    require_endpoint(d)
    before = raw(home(d)/"qualification.json")
    current = audit(d)
    check(before == current == raw(home(d)/"qualification.json"), "local acceptance receipt changed")
    require_endpoint(d)
    return dict(answer(d, current), adapter_checked=True)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("run")
    opt = ap.add_mutually_exclusive_group()
    opt.add_argument("--inspect", action="store_true", help="read-only checks without adapter or stored receipt")
    opt.add_argument("--seal", action="store_true", help="save the offline receipt once, no adapter check")
    a = ap.parse_args()
    result = inspect(a.run, a.seal) if a.inspect or a.seal else qualify(a.run)
    print(json.dumps(result, sort_keys=True))
