"""Run actual OSR2→guard→RGMII pads and the V17 HDMI/UART regression."""
import argparse
import json
import os
from pathlib import Path
import re
import subprocess
import tempfile

import board19_io as base
import board19_osr2_profile as profile
from board19_pins import create, raw, check, sha, OUT, change
from stage_osr2 import BRIDGE, XYZ, MAC, run_path
from hdmi_guard_link import MODEL, OSS, make


def home(d):
    folder = OUT/("board19_osr2_io_"+d.name[5:])
    check(folder.resolve() == folder, "indirect OSR2 pad test")
    return folder


def inputs(d):
    profile.validate(d)
    link = change(raw(base.LINK), b"1494", b"1366", 3)
    link = change(link, b"1598", b"1278")
    link = change(link, b"1599", b"1279", 2)
    link = change(link, b"PASS real OSC9", b"PASS real OSR2")
    top = d/"src/contest_board_v9.v"
    integrated = make(link.decode("ascii"), raw(top).decode("ascii"))
    unit = change(raw(base.TEST), b"1494", b"1366", 7)
    unit = change(unit, b"1599", b"1279", 6)
    unit = change(unit, b"1407", b"1279")
    unit = change(unit, b"1400", b"1272")
    unit = change(unit, b"52:d=8'h43;53:d=bad ? 0 : 8'h39;", b"52:d=8'h52;53:d=bad ? 0 : 8'h32;")
    unit = change(unit, b"60:d=8'h06;61:d=8'h40;", b"60:d=8'h05;61:d=8'h00;")
    unit = change(unit, b"PASS OSC9", b"PASS OSR2")
    basic = base.guard.stimulus(unit.decode("ascii"), raw(base.PROBE).decode("ascii"))
    tests = {n:integrated if n in ("legacy", "hdmi_guard_shared_reset", "hdmi_guard_link") else basic
             for n in base.JOBS}
    sources = [d/"src"/n for n in base.SOURCES if n != "osr1_mac_v19.v"]+[d/"src"/XYZ, d/"src"/MAC]
    controls = (Path(__file__), Path(base.__file__), Path(base.link.__file__), Path(base.guard.__file__),
                Path(base.link.port.__file__), base.PROBE, base.LINK, base.TEST, MODEL, base.LEGACY, top,
                d/"assembly.json")
    meta = dict(run=d.name, physical=False, inputs={p.name:sha(raw(p)) for p in controls},
                sources={p.name:sha(raw(p)) for p in sources}, tests={n:sha(data) for n,data in tests.items()})
    return tests, sources, meta


def verify(d, seal=False):
    wd = home(d)
    meta = inputs(d)[2]
    logs = {n:raw(wd/(n+".log")) for n in base.JOBS}
    meta["checks"] = {n:dict(result=base.validate(n, data.decode("utf-8")), sha=sha(data))
                      for n,data in logs.items()}
    receipt = wd/"receipt.json"
    if seal:
        create(receipt, json.dumps(meta, sort_keys=True, indent=2).encode("ascii"))
    check(json.loads(raw(receipt)) == meta, "OSR2 pad checks changed")
    return sha(raw(receipt))


def run(d):
    tests, rtl, record = inputs(d)
    folder = home(d)
    folder.mkdir()
    env = dict(os.environ, PATH=os.pathsep.join([str(OSS/"bin"), str(OSS/"lib"), os.environ["PATH"]]))
    with tempfile.TemporaryDirectory(dir=folder) as wd:
        for name in base.JOBS:
            legacy = name == "legacy"
            sources = [base.LEGACY if legacy and p.name == BRIDGE else p for p in rtl]
            (Path(wd)/"test.sv").write_bytes(tests[name])
            top = "hdmi_guard_link" if legacy else name
            cmd = [OSS/"bin/iverilog.exe", "-g2012", "-s", "GRS_INST", "-s", top,
                   "-o", "run.vvp", MODEL, *sources, "test.sv"]
            result = subprocess.run(cmd, cwd=wd, env=env, capture_output=True, text=True, timeout=90)
            if result.returncode or re.search(r"error|expects|unknown|pruning|padding", result.stderr, re.I):
                raise RuntimeError(name+" "+result.stderr[-650:])
            rv = subprocess.run([OSS/"bin/vvp.exe", "run.vvp"], cwd=wd, env=env, capture_output=True,
                                text=True, timeout=1800, creationflags=subprocess.CREATE_NO_WINDOW |
                                subprocess.IDLE_PRIORITY_CLASS)
            text = rv.stdout+rv.stderr
            create(folder/(name+".log"), text.encode("utf-8"))
            check(bool(rv.returncode) == legacy, text[-480:])
            print(name, base.validate(name, text), flush=True)
    check(inputs(d)[2] == record, "OSR2 guard inputs changed")
    return verify(d, seal=True)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("run")
    ap.add_argument("--simulate", action="store_true")
    args = ap.parse_args()
    print((run if args.simulate else verify)(run_path(args.run)))
