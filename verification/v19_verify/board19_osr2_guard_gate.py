"""Offline Guard42 evidence and SRAM candidate validation. No board access."""
import argparse
from contextlib import redirect_stdout
import io
import json
from pathlib import Path

import board19_gate as base
import board19_osr2_guard_pins as pins
import board19_osr2_startup as startup
import board19_osr2_wake as wake
import stage_osr2_guard as design
from board19_pins import raw, create, check, sha

ROUTE = Path(__file__).with_name("route_osr2_guard.ps1")


def provenance(d):
    inputs = design.verify(d)
    check(inputs["guard42"] and inputs["receiver_mode"]=="OSR2" and inputs["version"]==4 and
          inputs["slot_ticks"]==2160 and inputs["high_water"]==26 and
          inputs["unchanged_final_registers"],"not the approved 42 Hz configuration")
    with redirect_stdout(io.StringIO()):
        wake.inspect(d,False)
    data = raw(pins.location(d,"wake")/"wake.json")
    timing = json.loads(data)
    check(timing["release_delta_ticks"]==10059 and timing["enter_ae_ticks"]==6873505 and
          not timing["physical_frame_skew_measured"],"unexpected SCCB release or power-up time")
    return dict(design=sha(raw(d/"assembly.json")),workers=pins.suite(d),startup=startup.verify(d),
                wake=sha(data),release_delta_ticks=timing["release_delta_ticks"],
                script=sha(raw(Path(__file__))),route_script=sha(raw(ROUTE)),
                firmware="OSR2_GUARD42",rate_mode="VGA D96 42.02",manual_reference_mhz=24,
                conditional_peak_mhz=784,sensor_clock_measured=False,external_pass=None)


def preflight(d):
    before = provenance(d)
    base.parent()
    pins.worker(d,"mac","--verify")
    pins.worker(d,"profile")
    pins.worker(d,"io")
    pins.worker(d,"packets")
    packets = json.loads(raw(pins.home(d)/"packets.json"))
    check(len(packets["tests"])==8 and packets["complete"]==34 and packets["bad_lines"]==6
          and packets["scans"]==55 and packets["packets"]==46427 and
          all(t["slots"][0]>=2160 and t["peak"]<26 and t["emergency"]==0 and
              t["peak_100us"]<=6 and t["peak_1ms"]<=58 for t in packets["tests"]),
          "incomplete Guard42 exposure, HDMI, packet or pacing coverage")
    top = base.elaborate(d,pins.home)
    check(before==provenance(d),"changed camera proof")
    return dict(before,full_design=top,exposures=packets["complete"],physical=False)


def audit(d):
    before = provenance(d)
    # Audit performs the original complete OSR2 route, MAC, packet,
    # endpoint binding, pin-level, PLL and V17 provenance checks on the
    # new project. Endpoint environment comparison is reserved for qualify.
    report = json.loads(pins.worker(d,"audit"))
    check(before==provenance(d) and report["run"]==d.name and report["accepted"]==34
          and report["packets"]==46427 and report["rejected"]==6 and report["scans"]==55
          and report["sha"]==sha(raw(d/base.BIT)) and report["source"]==before["design"]
          and report["sta"]["internal_pass"] is True and report["external_pass"] is None,
          "incomplete or changed guarded route")
    report["guard42"] = before
    return json.dumps(report,sort_keys=True,indent=2,allow_nan=False).encode("ascii")


def answer(d,report,checked):
    record = json.loads(report)
    return dict(base.answer(d,report),protocol="OSR2",adapter_checked=checked,offline_only=not checked,
                firmware="OSR2_GUARD42",startup=record["guard42"]["startup"])


def inspect(run,seal=False):
    d = design.run_path(run)
    body = audit(d)
    if seal:
        create(pins.home(d)/"qualification.json",body)
    return answer(d,body,False)


def qualify(run):
    d = design.run_path(run)
    base.require_endpoint(d)
    receipt = pins.home(d)/"qualification.json"
    before = raw(receipt)
    body = audit(d)
    check(before==body==raw(receipt),"Guard42 receipt mismatch")
    base.require_endpoint(d)
    return answer(d,body,True)


if __name__=="__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("run")
    group = p.add_mutually_exclusive_group()
    group.add_argument("--preflight",action="store_true")
    group.add_argument("--inspect",action="store_true")
    group.add_argument("--seal",action="store_true")
    opt = p.parse_args()
    if opt.preflight:
        data = preflight(design.run_path(opt.run))
    else:
        data = inspect(opt.run,opt.seal) if opt.seal or opt.inspect else qualify(opt.run)
    print(json.dumps(data,sort_keys=True))
