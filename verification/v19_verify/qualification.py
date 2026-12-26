"""Private SRAM qualification and detached session binding. No operations on the cable."""
import argparse
import json
from pathlib import Path
import re

from dev_roll import ROOT, require
from dev_pixels import RESULTS, get, sha
import qualify_legacy as legacy
from live_binding import station_id

NAME = r"trial19_\d{8}_\d{6}_\d{3}"
OSR = r"(?:osr[12]|osr2_guard42)_\d{8}_\d{6}_\d{6}_s[123]"
V17_SCAN = "1547a029f656bb8751e453b852730e2b595440cb3ac4d1baee6fcb0ba79fc6fe"
FIRST_OSR1_VERIFIER = "9b812553b54faac4564b30db7edba695e406d2c93eeb56b50bf98e8730b3353f"
FIRST_OSR1_RECORD = "415f469523709b10090633807f569aebacca9f8a7e7a6ab79a96659ce576dffc"


def signature(run):
    if run == legacy.V17:
        return legacy.qualify(run)
    require(re.fullmatch(OSR, run), "unsupported SRAM image")
    if run.startswith("osr2_guard42_"):
        from board19_osr2_guard_gate import qualify
    elif run.startswith("osr2_"):
        from board19_osr2_gate import qualify
    else:
        from board19_gate import qualify
    data = qualify(run)
    require(data["run"] == run and data["protocol"] == run[:4].upper() and data["adapter_checked"]
            and data["internal_pass"] and data["external_pass"] is None and not data["programmed"]
            and not data["screen_verified"] and not data["verified_on_board"],
            "wrong bitstream protocol or proof")
    return data


def assemble(proof, optics):
    run = proof["run"]
    osr = run != legacy.V17
    require(not osr or re.fullmatch(OSR, run), "run")
    expected = ROOT/".sim_out"/("v19" if osr else "pds_v10")/run
    bit = Path(proof["bit"])
    require(expected.resolve(strict=True) == expected and bit.resolve(strict=True) == bit
            and bit.name == "contest_board_v9.sbit" and expected in bit.parents
            and re.fullmatch(r"[a-f0-9]{64}", proof["receipt"])
            and sha(bit) == proof["sha"], "private SRAM digest")
    if not osr:
        require(proof["sha"] == legacy.previous.BIT_HASH and proof["receipt"] == legacy.TIMINGS[run],
                "V17 proof")
    return dict(run=run, file=str(bit), sha=proof["sha"], receipt=proof["receipt"],
                transport=run[:4].upper() if osr else "OSC9", calibration_parent=legacy.TIMINGS[legacy.V17],
                mode="sram_only", private=True, epoch=99, port=52010, sensor_class=42,
                pass_internal=True, external_pass=None, screen_verified=False,
                measurement_verified=False, grid=optics["grid"], wire_id=optics["wire_id"],
                profile=optics["profile"], assembly=sha(expected/"assembly.json"),
                verifier=sha(Path(__file__)))


def preflight(run):
    proof = signature(run)
    optics = legacy.locked(legacy.timing(legacy.V17), legacy.TIMINGS[legacy.V17])
    return assemble(proof, optics)


def log(path):
    raw = path.read_bytes()
    return raw.decode("utf-16" if raw[:2] == b"\xff\xfe" else "utf-8-sig", "replace")


def check_logs(folder, w):
    done = log(folder/"result.txt").split()
    require(len(done) == 3 and done[1:] == [w["run"], "DONE=1"], "no complete SRAM load")
    for stage in ("scan", "load"):
        cmds = ["cfg_scan_chain"]
        if stage == "load":
            cmds += ["cfg_assign_file -file {"+Path(w["file"]).as_posix()+"}", "cfg_program"]
        require(log(folder/(stage+".tcl")).splitlines() == cmds+["exit"], "unexpected programmer command")
        data = log(folder/(stage+".log"))
        require("cfg_scan_chain successfully" in data and not re.search(r"^E:", data, re.M)
                and len(re.findall(r"^Cable index ", data, re.M)) == 1
                and len(re.findall(r"^PG2L200H\s*$", data, re.M)) == 1
                and data.count("This device configure situation") == 1,
                "JTAG scan or chain count")
        if stage == "load":
            require("cfg_program successfully" in data and "The done bit is 1" in data, "SRAM status")


def decode(name, full=False):
    require(re.fullmatch(NAME, name), "trial name")
    folder = RESULTS/name
    require(folder.resolve(strict=True) == folder, "trial folder")
    w = get(folder/"verified.json")
    check_logs(folder, w)
    ip, mac = legacy.board.address()
    require(mac == legacy.receiver(ip), "wrong station port")
    optics, geom, grid = legacy.camera(ip, mac)
    if full:
        proof = signature(w["run"])
    else:
        proof = dict(run=w["run"], bit=w["file"], sha=w["sha"], receipt=w["receipt"])
    expected = assemble(proof, optics)
    if w["run"] == legacy.V17 and w["verifier"] == V17_SCAN:
        # Earlier V17 scan predates OSR2 support. All scan, source, bitstream,
        # NIC, camera and UART checks still run, no arbitrary build aliases.
        expected["verifier"] = V17_SCAN
    elif (w["run"].startswith("osr1_") and w["verifier"]==FIRST_OSR1_VERIFIER
          and sha(folder/"verified.json")==FIRST_OSR1_RECORD):
        # Only the original sealed OSR1 control was loaded before guard42
        # was added. Match its exact receipt; leave all other fields checked.
        expected["verifier"] = FIRST_OSR1_VERIFIER
    require(expected == w, "qualification changed")
    base = station_id(name, w["run"], folder, w)
    base.update(transport=w["transport"], capture_class=42, scanner=sha(folder/"scan.log"),
                programmer=sha(folder/"load.log"))
    return base, geom, grid


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("run")
    args = parser.parse_args()
    print(json.dumps(preflight(args.run), separators=(",", ":")))
