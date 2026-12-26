"""Read-only audit of the exact V17 image after the repository move.

The old V16/V17 reports are immutable. Rebuild the optical parent with the
current tools, check the two entire manifests and the actual bytes, repeat
the bridge tests, reparse the implementation, check the fixed test logs.
No device operations, no replacement or write-back of historical receipts.
"""
from pathlib import Path
import json
import re

from dev_roll import require
import detail_release as previous
from dev_pixels import sha, get
from optical_gate import timing, receiver
from panel_test import signature, OUT, HERE
import detail_route as route
import guard_panel as board
import panel_proof

V17 = previous.RUN
V16 = previous.design.SOURCE
# Original timing receipts and new assembler pinned after generated-file comparison.
TIMINGS = {V16: "a6db6074a7a152430a72372a1b113644e3783a182a02467aafaaad7115a90b42",
           V17: "8ab8fa91af799180f2e579e212b0180ee5631040285180592d30a81fe829e8fe"}
MOVED = "b79e5fba4f7f7aa8a9517c4adcdd0e018f32f9790e33d661a73aa5bbac854890"
OLD_ART = "36d40e9dfedbf22fd4246949d0ce3b45031fec1102e65612bec366293cbf370e"
NEW_ART = "47c34bb2870b9f131557632a1ce98adcbf7d172ee55b7da99c87fbcab7699ccc"


def locked(path, expected):
    require(path.resolve(strict=True) == path and sha(path) == expected, "changed evidence " + path.name)
    return get(path)


def same_except(a, b, *keys):
    return (a.keys() == b.keys() and all(k in a for k in keys)
            and all(a[k] == b[k] for k in a.keys()-set(keys)))


def camera(ip, mac):
    a, b = board.project(V16), board.project(V17)
    old = locked(a/"assembly.json", previous.design.DIGEST)
    # Regenerates the full camera + compute + network hierarchy for this NIC.
    source, rec, geom, grid = board.render(a, ip, mac, old["display_parent"])
    require(board.sha(board.dump(rec)) == MOVED and
            same_except(old, rec, "assembler", "panel_layout") and
            same_except(old["panel_layout"], rec["panel_layout"], "source_guard", "assembler", "generators")
            and {p.name: board.read(p) for p in (a/"src").iterdir()} == source,
            "V16 source/NIC mismatch")
    cur = previous.design.verify(b)
    require(cur["parent"] == V16 and cur["display_version"] == 17 and cur["physical"] is False
            and set(cur["files"]) == set(rec["files"]) and
            {k for k in rec["files"] if rec["files"][k] != cur["files"][k]} ==
            {previous.design.HEADER, previous.design.PREVIEW, previous.design.CELL},
            "V17 changed more than the three display files")
    proof = locked(timing(V17), TIMINGS[V17])
    require(proof["wire_id"] == geom.wire.calib_id and proof["epoch"] == geom.wire.epoch == 99
            and proof["grid"] == board.sha(grid) and proof["profile_json"] == board.sha(board.dump(rec["profile"]))
            and proof["rate"] == rec["rate"] and rec["rate"]["clock_per_pair"] == 3792*492
            and rec["rate"]["dvp_hz"] == 78_400_000 and proof["sources"] == sha(b/"assembly.json")
            and proof["sha"] == sha(b/route.BIT) == previous.BIT_HASH,
            "camera, rate or bitstream mismatch")
    geom.capture_class = 42
    return proof, geom, grid


def check_units(folder, recorded):
    current = signature(folder/"src")
    require(same_except(recorded, current, "check") and
            same_except(recorded["check"], current["check"], "panel_art.py") and
            recorded["check"]["panel_art.py"] == OLD_ART and
            current["check"]["panel_art.py"] == NEW_ART, "changed raster checker")
    src = (HERE/"panel_art.py").read_bytes()
    require(src.count(b"ROOT=Path(__file__).resolve().parents[3]") == 1 and
            board.sha(src.replace(b"ROOT=Path(__file__).resolve().parents[3]",
                                  b"ROOT=Path(__file__).resolve().parents[2]")) == OLD_ART,
            "raster generator delta")


def verify_history(folder, recorded):
    # The old Verilator campaign's only checker edit was the project root.
    trace = recorded["trace"]
    require(re.fullmatch(r"async_\d{8}_\d{6}_\d{6}", trace) is not None, "trace name")
    base = OUT/trace
    require(base.resolve(strict=True) == base, "trace path")
    data = locked(base/"async.json", recorded["proof"])
    check_units(folder, {k: data[k] for k in ("inputs", "check")})
    require(all(recorded[k] == v for k, v in data.items()) and data["hz"] == 42
            and data["synthetic"] and data["pixels"] == 70041600 and
            data["cpp"] == sha(HERE/"panel_stream.cpp") and data["driver"] == sha(HERE/"panel_stream.py")
            and recorded["verifier"] == sha(Path(panel_proof.__file__))
            and set(data["files"]) == {"compile.log", "verilate.log", "run.log"}, "V16 raster identity")
    for name, value in dict(data["files"], **{"images.bin": recorded["reference"],
                        "sample.bin": recorded["test_input"], "words.bin": recorded["certificate"]}).items():
        f = base/name
        require(f.resolve(strict=True) == f and sha(f) == value, "V16 raster file")
    lines = [f"PASS raster {i} active {(i+1)*921600}" for i in range(76)]
    lines.append("PASS async full scan 42 FPS 94050000 cycles 70041600 pixels, fresh to stale")
    require((base/"run.log").read_text("ascii").splitlines() == lines, "incomplete V16 scan")


def bridge(folder, old):
    test = route.bridge.simulate(folder/"src")
    names = ("hdmi_guard_test.py", "tb_probe_bus.sv")
    require(same_except(old, test, "inputs") and same_except(old["inputs"], test["inputs"], *names)
            and len(test["checks"]) == 4 and not test["physical"], "bridge results changed")
    # Only the probe path and the responder's CRLF changed. Compare both
    # originals and the current source bytes. The simulated stimulus must match.
    probe = Path(route.bridge.__file__)
    responder = HERE.parent/"hdmi_probe_v11"/names[1]
    for f, body in ((probe, probe.read_bytes().replace(b'"hardware/pds_board_vga64/', b'"pds_board_vga64/')),
                    (responder, board.lf(responder.read_bytes()))):
        require(test["inputs"][f.name] == sha(f) and old["inputs"][f.name] == board.sha(body),
                "unexpected bridge checker edit")
    return {k: test["inputs"][k] for k in names}


def qualify(run):
    require(run == V17, "unsupported V17")
    ip, mac = board.address()
    require(mac == receiver(ip), "endpoint mismatch")
    proof, geom, grid = camera(ip, mac)
    before = locked(timing(V16), TIMINGS[V16])
    upstream = before["display_parent"]
    optical = previous.regular.swift_gate.verify(upstream, ip)
    previous.regular.swift_gate.qualify_frames(optical["sim"])
    require(proof["detail_parent"] == dict(run=V16, receipt=TIMINGS[V16]) and
            before["sources"] == previous.design.DIGEST and
            before["inherited"]["assembly"] == optical["sources"] and
            all(optical[k] == before[k] == proof[k] for k in
                ("epoch", "rate", "profile", "profile_json", "sim", "wire_id", "grid"))
            and proof["grid"] == board.sha(grid) and len(proof["sim"]["tests"]) == 8
            and proof["wire_id"] == geom.wire.calib_id, "sensor trials")
    audits = {}
    for name, reference, verifier in ((V16, before, previous.regular), (V17, proof, previous)):
        d = board.project(name)
        log = (d/"build.log").read_text(errors="replace")
        require(reference["pass_internal"] and reference["private"] and reference["metric"]
                and not reference["measurement_verified"] and reference["port"] == 52010
                and reference["auditor"] == sha(Path(verifier.__file__))
                and sha(d/"elab.log") == reference["elab"]
                and not re.search(r"(?i)error|unknown module|dangling|expects|pruning|padding|too (many|few)",
                                  (d/"elab.log").read_text(errors="replace"))
                and re.search(r"^GBE_V9_COMPLETE\s*$", log, re.M)
                and not re.search(r"^E:|Adm-4096", log, re.M)
                and (d/"status.log").read_text("ascii").splitlines()[-1].endswith(" DONE "+name),
                "incomplete board implementation")
        raster = locked(d/board.EVIDENCE, reference["display"]["layout"]["receipt"])
        require(raster["assembly"] == sha(d/"assembly.json") and
                dict(raster,receipt=sha(d/board.EVIDENCE)) == reference["display"]["layout"],
                "raster identity")
        if name == V16:
            verify_history(d, raster)
            test = {k:v for k,v in reference["display"].items() if k != "layout"}
        else:
            scan = locked(d/previous.design.RECEIPT, previous.SCAN_HASH)
            check_units(d, scan["units"])
            # The immutable old signature was checked above. Run the original
            # parser on a copy with the identically verified relocated checker.
            route.scan.validate(d, dict(scan, units=signature(d/"src")))
            require(scan["packet_trial"] == sha(route.scan.suite.rtl.target(upstream)/"summary.json")
                    and raster["detail"] == previous.SCAN_HASH and not raster["physical"], "packet proof")
            test = raster["bridge"]
        audits[name] = bridge(d, test)
        route_info = route.layout.confirm(d)
        sta = route.timing.validate(d)
        gray = route.queue(d)
        xyz = route.module(d/"prj_tasks/pnr_1/place_route/contest_board_v9.ror")
        video = route.check_video(d)
        bit = d/route.BIT
        require(bit.resolve(strict=True) == bit == Path(reference["file"])
                and sha(bit) == reference["sha"] and bit.stat().st_size > 10000 and
                route_info["clocks"]["sites"] == route.layout.probe.SITE and
                sta == reference["sta"] and sta["internal_pass"] and len(sta["clocks"]) == 5
                and sta["seed"] == int(name[-1]) and gray == reference["queue"]
                and sta["gray_dff_count"] == gray["count"] == 24
                and xyz == reference["placed_xyz"] and video == reference["video_delays"]
                and set(video) == {"FAST","SLOW"}
                and min(min(v["pre_edge_budget_ns"],v["post_edge_budget_ns"]) for v in video.values()) > 0,
                "implementation or bitstream changed")
        if name == V17:
            final = locked(d/previous.design.ROUTE, proof["routed_receipt"])
            require(final["sha"] == previous.BIT_HASH and final["reader"] == sha(Path(route.__file__))
                    and final["implementation"] == route_info and route_info["profile"] == route.PINS
                    and final["internal_pass"] and final["external_pass"] is None and not final["screen_verified"]
                    and all(final[k] == proof[k] for k in ("sta", "queue", "video_delays", "placed_xyz")),
                    "V17 routed implementation")
    return dict(run=V17, bit=str(bit), sha=previous.BIT_HASH, receipt=TIMINGS[V17],
                tester=sha(Path(__file__)), bridge_checks=audits, migrated_manifest=MOVED,
                external_ports=len(sta["unconstrained"]), protocol="OSC9")


if __name__ == "__main__":
    validated = qualify(V17)
    print("PASS V17 source, frame simulation, bridge, timing and SRAM hash", validated["sha"])
