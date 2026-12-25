"""Bind the specific routed display-only delta to the original private E99 gates.

No programmer, socket or physical link operation lives here. The general
board loader must still check the actual interface, cable, part and DONE.
Both the exact V16 optical build and the new V17 evidence must be present.
"""
import argparse
from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import re
import detail_route as transfer
import detail_panel as design
import guard_panel as previous
import hdmi_guard_gate as regular
from guard_panel import LAYOUT, MAC, project, read, dump, sha
from optical_gate import timing, get, store, receiver
from dev_pixels import require, sha as file_hash


RUN="guard42_20261223_201951_375764_s1"
BIT_HASH="85bb653bd7c54e482de709b1ce0621eabfe5c855a3bf45a43eb5cf7fff43a1bd"
SCAN_HASH="b6542711df175f872bd64f021759c5d8f92d9e44d9c74140e5a712408e068730"


def verify(run, ip, mac):
    """Compose a decoder from the original release; no private fields are guessed."""
    require(run==RUN,"unrecognized detail build")
    d=project(run)
    current=design.verify(d)
    require(current["parent"]==design.SOURCE and current["display_version"]==17
            and current["physical"] is False,"unexpected display project")
    rec,geom,grid=previous.verify(design.SOURCE,ip,mac)
    require(sha(dump(rec))==design.DIGEST and rec["epoch"]==99 and
            rec["mode"]=="guard42_display" and geom.wire.epoch==99,"optical baseline")
    old=rec["files"]
    new=current["files"]
    require(set(old)==set(new) and {k for k in old if new[k]!=old[k]}==
            {design.HEADER,design.PREVIEW,design.CELL},"not a display delta")
    require(old[MAC]==new[MAC] and old[previous.TOP]==new[previous.TOP],"sensor or MAC changed")
    return dict(rec,files=new,detail=current),geom,grid


def evidence(d,rec):
    require(d==project(RUN) and rec["detail"]==design.verify(d),"unbound variant")
    scan=transfer.qualify(d)
    raster=d/previous.EVIDENCE
    require(raster.resolve(strict=True)==raster and file_hash(d/design.RECEIPT)==SCAN_HASH,
            "other raster or scan")
    report=dict(engine="detail_v17_verilator",synthetic=True,physical=False,run=RUN,
                detail=SCAN_HASH,assembly=scan["assembly"],bridge=transfer.bridge.simulate(d/"src"))
    require(read(raster)==dump(report),"unverified detail display")
    return dict(report,receipt=file_hash(raster))


def routed(d):
    path=d/design.ROUTE
    require(d==project(RUN) and path.resolve(strict=True)==path,"wrong physical receipt")
    build=(d/"build.log").read_text(errors="replace")
    require(re.findall(r"^GBE_V9_COMPLETE\s*$",build,re.M) and
            not re.search(r"^E:|Adm-4096",build,re.M) and
            (d/"status.log").read_text("ascii").splitlines()[-1].endswith(" DONE "+RUN),
            "unfinished build")
    with redirect_stdout(io.StringIO()):
        report=transfer.report(d)
    require(read(path)==dump(report) and report["sha"]==BIT_HASH and report["internal_pass"]
            and report["sta"]["seed"]==int(RUN[-1]) and report["queue"]["count"]==24 and
            not report["screen_verified"] and report["external_pass"] is None and
            not report["programmed"],"unexpected implementation")
    require(set(report["video_delays"])=={"FAST","SLOW"} and all(
        min(v["pre_edge_budget_ns"],v["post_edge_budget_ns"])>0 for v in report["video_delays"].values()),
        "video timing envelope")
    return report


def audit(run,local):
    require(run==RUN,"other project")
    # Regenerate the parent through the full production optical audit. None
    # of its route, video, bitstream, hashes or display tests transfer.
    parent=regular.report(design.SOURCE,local)
    previous_path=timing(design.SOURCE)
    require(previous_path.resolve(strict=True)==previous_path and parent==get(previous_path)
            and parent["pass_internal"] and parent["private"] and not parent["measurement_verified"]
            and parent["sources"]==design.DIGEST and parent["epoch"]==99,
            "unverified optical release")
    d=project(run)
    record,geom,grid=verify(run,local,receiver(local))
    require(record["display_parent"]==parent["display_parent"] and parent["grid"]==sha(grid)
            and parent["wire_id"]==geom.wire.calib_id and parent["profile_json"]==sha(dump(record["profile"]))
            and parent["rate"]==record["rate"],"profile changed")
    trial=evidence(d,record)
    proof=routed(d)
    # Keep only packet-level evidence and identifiers, never a parent
    # implementation property or a historical display result.
    same=("epoch","grid","inherited","measurement_verified","metric","mode","port","private",
          "profile","profile_json","rate","sim","wire_id","display_parent")
    return dict({k:parent[k] for k in same},run=run,display_version=17,
                detail_parent=dict(run=design.SOURCE,receipt=file_hash(previous_path)),
                routed_receipt=file_hash(d/design.ROUTE),auditor=file_hash(Path(__file__)),
                display=dict(trial["bridge"],layout=trial),sources=file_hash(d/"assembly.json"),
                elab=file_hash(d/"elab.log"),sta=proof["sta"],placed_xyz=proof["placed_xyz"],
                video_delays=proof["video_delays"],queue=proof["queue"],external_pass=None,
                file=(d/transfer.BIT).as_posix(),sha=proof["sha"],pass_internal=proof["internal_pass"],
                screen_verified=False)


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("local")
    cli.add_argument("run",choices=[RUN])
    modes=cli.add_mutually_exclusive_group(required=True)
    for arg in ("pre","save","program-check"):modes.add_argument("--"+arg,action="store_true")
    a=cli.parse_args()
    record=audit(a.run,a.local)
    path=timing(a.run)
    require(path.resolve()==path,"receipt path")
    if a.pre:
        print("PASS display-only V17 delta, optical baseline, raster, STA and bitstream")
        return
    if a.save:
        store(path,record,True)
        print("SAVED INTERNAL CHECK ONLY",a.run,record["sha"])
    require(path.resolve(strict=True)==path and get(path)==record,"unbound detail receipt")
    if a.program_check:
        print(json.dumps(dict({k:v for k,v in record.items() if k!="sta"},receipt=file_hash(path))))


if __name__=="__main__":main()
