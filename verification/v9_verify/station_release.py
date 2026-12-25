"""Verify the exact PG200 application, implementation and bench before use. Never opens hardware."""
from pathlib import Path
from report_station_pds import verify,sha,read,V9,ROOT,SIM,need,rel
import argparse,json,sys,contextlib,io,zipfile
from report_io import directory

SYNC="sync_pds_20261220_142930_610"
SYNC_EVIDENCE="d0803124758817151d7b76d2db51b83202105b6fad46c22cdb4d3526017849aa"
HOST=ROOT/"software/host_pc"
sys.path.insert(0,str(HOST))


def verified_live(name):
    from local_live import seal,compare,verify_receipt
    d=directory(name,"live_sim")
    f=V9/(name+".json")
    obj=read(f)
    need(obj["project"]==name and obj["job"]==seal(d) and obj["simulated_only"] is True and obj["passed"] is True,
         "missing matching live functional result")
    need(obj["raw"]==sha(d/"hashes.json") and obj["runner_sha256"]==sha(d/"src/local_live.py"),
         "incomplete functional witness")
    # An independent, byte-exact reconstruction of every case is stronger than a log marker.
    proof=verify_receipt(d)
    for group,profiles in (("identity",{"normal","late","short","unlock","unplug","skew"}),
                           ("synthetic",{"remap","remap_late"})):
        cases=obj["tests"][group]["cases"]
        need(set(cases)==profiles,"missing integration case")
        for label,result in cases.items():
            path=d/group/label
            need(result["log_hash"]==sha(path/"run.log") and result["exit"]==0 and not result.get("failure") and
                 result["wire_hash"]==sha(path/"frames.wire"),label+" evidence")
            if label.endswith("late"):need(result["fields"]["deferred"]>=2,"untested frame retirement")
    compare(obj)
    return d,f,proof


def preflight(run,bench=None,audit=None):
    kind=run.split("_")[0]
    need(kind in ("sync","live","gbe"),"Only D603 and corrected OSC9 images are eligible here")
    b=verify(run)
    file=V9/("route_"+run+".json")
    need(b==read(file) and b["internal_pass"] and b["bit"] and b["physical_tested"] is False,"post-route evidence")
    bit=(ROOT/b["bit"]).resolve(strict=True)
    need(bit.is_relative_to(SIM/run) and bit.suffix==".sbit" and sha(bit)==b["sha256"],"bitstream identity")
    extra={}
    if kind=="sync":
        from cloud_sync_exchange import audit as verify_uart
        need(run==SYNC and not bench and not audit,"unsupported UART image")
        with contextlib.redirect_stdout(io.StringIO()):proof,_=verify_uart(SYNC_EVIDENCE)
        mode="D603"
    else:
        need(bench,"specify --bench with the verified Windows functional run")
        d,proof,replay=verified_live(bench)
        need(all(sha(p)==b["sources"][p.name] for p in (d/"src").glob("*.v")),"live RTL vs route")
        src=SIM/run/"src"
        profile=src/"depth_profile.json"
        cfg=read(profile)
        if cfg["wire_id"]:
            from workstation_depth_v9 import ProfileLock
            from build_depth_profile import checked,write_profile
            import tempfile
            source=Path(cfg["source"])
            need(audit and Path(audit).resolve()==(ROOT/"verification/teammate_field_kit/CAPTURE_AUDIT_REPORT.md").resolve(),
                 "canonical audit required")
            lock=ProfileLock(profile,source,Path(audit))
            lock.check()
            # Independent regeneration from the measured camera, including ROM and HDL constants.
            data,settings=checked(source,Path(audit),cfg["epoch"],cfg["params"]["BUF_ROWS"])
            with tempfile.TemporaryDirectory(dir=SIM) as tmp:
                with contextlib.redirect_stdout(io.StringIO()):write_profile(Path(tmp),data,settings)
                need(read(Path(tmp)/"depth_profile.json")==cfg and sha(Path(tmp)/"grid_boot.hex")==sha(src/"grid_boot.hex")
                     and (Path(tmp)/"depth_profile.vh").read_text().splitlines()[:-1]==(src/"depth_profile.vh").read_text().splitlines()[:-1],
                     "calibration differs from implemented ROM or HDL")
            mode="OSC9_physical"
            extra=dict(optical_profile=rel(profile),calibration=rel(source),audit=rel(Path(audit).resolve()),
                       profile_signature=lock.signature)
        else:
            need(not audit and not cfg["swap"] and cfg["mode"]=="diagnostic_identity","wrong profile selection")
            for n in ("depth_profile.vh","grid_boot.hex"):
                routed=(src/n).read_text().replace((src/"grid_boot.hex").as_posix(),"grid_boot.hex")
                need(routed.splitlines()==(d/"identity"/n).read_text().splitlines(),"simulated vs routed "+n)
            mode="OSC9_identity"
        # Require actual pin reports, including the control lines outside packed buses.
        # These are FPGA pad envelopes. They do not certify the receiver/PCB.
        from check_pin_times import audit as pin_audit
        envelope=pin_audit(run)
        need(envelope["internal_pass"] and not envelope["external_verified"],"unexpected pin evidence")
        extra.update(raw_replay=rel(replay),raw_replay_sha256=sha(replay),
                     pin_envelope_ps=envelope["summary"],pin_assumptions=envelope["assumptions"])
        if kind=="gbe":
            phy=src.parent/"phy_test.json"
            extra.update(link_gate="RTL8211F negotiated 1000FD",phy_proof=rel(phy),phy_sha256=sha(phy))
    return dict(run=run,mode=mode,seed=b["seed"],bit=b["bit"],sha256=b["sha256"],calib_id=b["calib_id"],
                route=rel(file),route_sha256=sha(file),functional=rel(proof),functional_sha256=sha(proof),
                pins=b["pin_count"],internal_pass=True,external_timing_verified=False,field_verified=False,**extra)


def portable(info):
    need(info["mode"] in ("D603","OSC9_identity"),"private optical profile stays in the project")
    folder=V9/"firmware"
    folder.mkdir(exist_ok=True)
    stem=info["mode"]+"_"+info["sha256"][:12]
    name=stem+".sbit"
    note=("D603: COM9 921600 diagnostic only. Does not drive the OSC9 station." if info["mode"]=="D603" else
          "OSC9: VGA UDP 52010 diagnostic only. No metric depth, cloud or LED distance until real calibration.")
    contents={name:(ROOT/info["bit"]).read_bytes(),
              "manifest.json":json.dumps(info,indent=2,ensure_ascii=False).encode("utf8"),
              "README.txt":("PG2L200H-6 FBB676. SRAM only. No Flash. No external I/O timing or real-board proof.\n"+
                 note+"\nSee docs/V9_CONTEST_STATION.md in the project for limits and verification.\n").encode("ascii"),
              "verify.ps1":("$ErrorActionPreference='Stop'\n$expected='"+info["sha256"]+"'\n"+
                "$actual=(Get-FileHash -LiteralPath (Join-Path $PSScriptRoot '"+name+"') -Algorithm SHA256).Hash\n"+
                "if($actual -ne $expected){throw 'unexpected file'}\nWrite-Output $actual\n").encode("ascii")}
    path=folder/(stem+".zip")
    if not path.exists():
        with zipfile.ZipFile(path,"x") as z:
            for k,b in contents.items():
                obj=zipfile.ZipInfo(k,(2026,12,20,0,0,0));obj.create_system=0
                z.writestr(obj,b,compress_type=zipfile.ZIP_DEFLATED,compresslevel=6)
    with zipfile.ZipFile(path) as z:
        need(z.namelist()==list(contents) and all(z.read(k)==v for k,v in contents.items()),"unverified archive")
    return dict(archive=rel(path),archive_sha256=sha(path))


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("run")
    ap.add_argument("--bench")
    ap.add_argument("--audit",type=Path)
    ap.add_argument("--package",action="store_true")
    a=ap.parse_args()
    out=preflight(a.run,a.bench,a.audit)
    if a.package:out.update(portable(out))
    print(json.dumps(out,ensure_ascii=False))

if __name__=="__main__":main()
