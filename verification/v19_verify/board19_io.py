"""Check OSR1 both sides of the HDMI quiet gate and the board pad models.

The first test intentionally combines the new MAC with the old gate. It must
fail *after* UART quiet, on packet 0 of the next frame. Remaining tests use
the exact staged gate. No serial, network or programming device is accessed.
"""
import argparse
import json
import os
from pathlib import Path
import re
import subprocess
import tempfile

from board19_pins import profile, create, raw, check, sha, run_path, OUT, change
from stage_osr import ROOT, BRIDGE
import hdmi_guard_link as link
import hdmi_guard_test as guard


PROBE = ROOT/"hardware/pds_board_vga64/hdmi_probe_v11/tb_probe_bus.sv"
LINK = link.HERE/"hdmi_guard_link.sv"
TEST = link.HERE/"hdmi_guard_tb.sv"
JOBS = ("legacy", "hdmi_guard_wire_test", "hdmi_guard_link", "hdmi_guard_shared_reset",
        "hdmi_guard_pad_test", "tb_probe_bus", "hdmi_guard_uart_test", "hdmi_guard_scan_test")
SOURCES = (BRIDGE, "ms7210_rom_v8.v", "xyz8_v12.v", "osc9_header_v12.v",
           "osr1_mac_v19.v", "contest_mac_v9.v", "latency_uart_v9.v", "uart_tx_8n2.v")
LEGACY = profile.PARENT/"src"/BRIDGE


def home(d):
    target = OUT/("board19_io_"+d.name[5:])
    check(target.resolve() == target, "linked pin receipt")
    return target


def inputs(d):
    profile.validate(d)
    s = d/"src"
    top = s/"contest_board_v9.v"
    harness = change(raw(LINK), b"1494", b"1110", 3)
    harness = change(harness, b"PASS real OSC9", b"PASS real OSR1")
    integration = link.make(harness.decode("ascii"), raw(top).decode("ascii"))
    wire = raw(TEST)
    wire = change(wire, b"1494", b"1110", 7)
    wire = change(wire, b"1400", b"1016")
    wire = change(wire, b"1407", b"1023")
    wire = change(wire, b"52:d=8'h43;53:d=bad ? 0 : 8'h39;",
                  b"52:d=8'h52;53:d=bad ? 0 : 8'h31;")
    wire = change(wire, b"PASS OSC9", b"PASS OSR1")
    single = guard.stimulus(wire.decode("ascii"), raw(PROBE).decode("ascii"))
    benches = {n: integration if n in ("legacy", "hdmi_guard_shared_reset", "hdmi_guard_link")
               else single for n in JOBS}
    paths = (Path(__file__), Path(guard.__file__), Path(link.__file__), Path(link.port.__file__),
             link.MODEL, PROBE, LINK, TEST, top, d/"assembly.json", LEGACY)
    meta = dict(run=d.name, physical=False, inputs={p.name: sha(raw(p)) for p in paths},
                tests={name: sha(data) for name, data in benches.items()},
                rtl={name: sha(raw(s/name)) for name in SOURCES})
    return benches, meta


def validate(name, text):
    passes = re.findall(r"^PASS .+$", text, re.M)
    if name == "legacy":
        fail = re.findall(r"FATAL: .+?(positive RGMII pin mismatch, tag=\s*0 n=\s*\d+ .+)", text)
        check(len(fail) == 1 and not passes and text.count("RX ") == 116 and
              "txctl=1 expect=0" in fail[0], "expected old guard to leak first packet after quiet")
        return fail[0]
    check(len(passes) == 1 and "FATAL" not in text and not re.search(r"^ERROR:", text, re.M),
          "failed pin trial "+name)
    return passes[0] + (" / " + link.check_uart(text) if name == "hdmi_guard_link" else "")


def verify(d, seal=False):
    folder = home(d)
    _, meta = inputs(d)
    checks = {}
    for name in JOBS:
        blob = raw(folder/(name+".log"))
        checks[name] = dict(result=validate(name, blob.decode("utf-8")), sha=sha(blob))
    meta["checks"] = checks
    receipt = folder/"receipt.json"
    if seal:
        create(receipt, json.dumps(meta, sort_keys=True, indent=2).encode())
    check(json.loads(raw(receipt)) == meta, "IO evidence changed")
    return sha(raw(receipt))


def run(d):
    benches, meta = inputs(d)
    folder = home(d)
    folder.mkdir()
    oss = link.OSS
    env = dict(os.environ, PATH=os.pathsep.join([str(oss/"bin"), str(oss/"lib"), os.environ["PATH"]]))
    with tempfile.TemporaryDirectory(dir=folder) as cwd:
        for name in JOBS:
            legacy = name == "legacy"
            rtl = [LEGACY if legacy and n == BRIDGE else d/"src"/n for n in SOURCES]
            (Path(cwd)/"test.sv").write_bytes(benches[name])
            top = "hdmi_guard_link" if legacy else name
            cmd = [oss/"bin/iverilog.exe", "-g2012", "-s", "GRS_INST", "-s", top,
                   "-o", "run.vvp", link.MODEL, *rtl, "test.sv"]
            result = subprocess.run(cmd, cwd=cwd, env=env, capture_output=True, text=True, timeout=90)
            if result.returncode or re.search(r"error|expects|unknown|pruning|padding", result.stderr, re.I):
                raise RuntimeError(name+" "+result.stderr[-900:])
            rv = subprocess.run([oss/"bin/vvp.exe", "run.vvp"], cwd=cwd, env=env, capture_output=True,
                                text=True, timeout=1500, creationflags=subprocess.CREATE_NO_WINDOW |
                                subprocess.BELOW_NORMAL_PRIORITY_CLASS)
            text = rv.stdout + rv.stderr
            create(folder/(name+".log"), text.encode("utf-8"))
            check(bool(rv.returncode) == legacy, name + " unexpected return code\n"+text[-500:])
            print(name, validate(name, text), flush=True)
    check(meta == inputs(d)[1], "pin inputs changed")
    return verify(d, seal=True)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("run")
    ap.add_argument("--simulate", action="store_true")
    opt = ap.parse_args()
    print((run if opt.simulate else verify)(run_path(opt.run)))
