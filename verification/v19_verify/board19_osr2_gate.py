"""Fail-closed OSR2 SRAM preflight. Never operate a device or a NIC."""
import argparse
import json
from pathlib import Path

import board19_gate as base
import board19_osr2_profile as profile
import board19_osr2_io as io
import board19_osr2_packets as packets
from board19_osr2_pins import home, raw, sha, create, check
from stage_osr2 import run_path, verify
from test_osr2 import verify_test


def audit(d):
    manifest = verify(d)
    previous = base.parent()
    bound = profile.validate(d)
    packet = verify_test(d)
    checked = io.verify(d)
    sta = base.implementation(d, previous)
    whole = base.elaborate(d, home)
    trace, digest = packets.verify(d)
    tests = trace["tests"]
    check(manifest["receiver_mode"] == "OSR2" and manifest["version"] == 4
          and manifest["samples"] == 240 and manifest["slot_ticks"] == 2160
          and manifest["high_water"] == 26 and len(tests) == 8
          and trace["complete"] == 34 and trace["bad_lines"] == 6 and trace["scans"] == 55
          and packet["packets"] == 1280 and packet["xyz"] == 12792, "unexpected OSR2 coverage")
    check(all(t["slots"][0] >= 2160 and t["peak"] < 26 and t["emergency"] == 0 and
              t["peak_100us"] <= 6 and t["peak_1ms"] <= 58 for t in tests), "pacing target not met")
    check(verify(d) == manifest and io.verify(d) == checked and verify_test(d) == packet and
          sha(raw(d/base.BIT)) == sta["hashes"][base.BIT.as_posix()] != base.PARENT_BIT, "stale OSR2 evidence")
    report = dict(run=d.name, source=sha(raw(d/"assembly.json")), parent=base.ROUTE,
                  sta=sta, profile=bound, elab=whole, io=checked, mac=packet, trace=digest,
                  rate=trace["clock_hz"], scans=trace["scans"], accepted=trace["complete"],
                  rejected=trace["bad_lines"], packets=trace["packets"],
                  bit=(d/base.BIT).as_posix(), sha=sta["hashes"][base.BIT.as_posix()],
                  programmed=False, physical=False, screen_verified=False, measurement_verified=False,
                  external_pass=None, checker=sha(raw(Path(__file__))), shared=sha(raw(Path(base.__file__))))
    return json.dumps(report, sort_keys=True, indent=2, allow_nan=False).encode("utf-8")


def inspect(run, seal=False):
    d = run_path(run)
    result = audit(d)
    if seal:
        create(home(d)/"qualification.json", result)
    return dict(base.answer(d, result), protocol="OSR2", adapter_checked=False, offline_only=True)


def qualify(run):
    d = run_path(run)
    base.require_endpoint(d)
    before = raw(home(d)/"qualification.json")
    current = audit(d)
    check(before == current == raw(home(d)/"qualification.json"), "OSR2 receipt mismatch")
    base.require_endpoint(d)
    return dict(base.answer(d, current), protocol="OSR2", adapter_checked=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("run")
    opt = p.add_mutually_exclusive_group()
    opt.add_argument("--inspect", action="store_true")
    opt.add_argument("--seal", action="store_true")
    a = p.parse_args()
    result = inspect(a.run,a.seal) if a.inspect or a.seal else qualify(a.run)
    print(json.dumps(result, sort_keys=True))
