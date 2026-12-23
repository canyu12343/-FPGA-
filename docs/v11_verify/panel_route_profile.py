"""Bind optional panel-only ROM and video PLL hints to a routed Guard trial.

Keep the optical assembly byte-identical, including its 80 pin constraints.
Store and regenerate the exact FDC passed to PDS. Never patch an existing
run. Normal guard checks also run on this branch.
"""
import argparse
import json
import re
from pathlib import Path
import guard_panel as board
import panel_pll_probe as probe

require=probe.check
digest=probe.digest
MARK="DIRECT_HDMI_PROFILE_V1"
PROOF="implementation_proof.json"
NAME="panel_implementation"


def material(d,kind):
    # Only these fixed constraints may be appended. No clock periods, false
    # paths, IO attributes, calibration entries or RTL change as a side effect.
    probe.ref(d)
    require((d/"src/panel_hud_v16.v").is_file(),"not a Chinese panel")
    require(kind in ("auto","instance","instance_prim"),"unsupported physical profile")
    original=(d/"src/io_v8.fdc").read_bytes()
    suffix=probe.rom_hints()+probe.locate(kind)
    fdc=original+b"\n"+suffix.encode("ascii")
    stamp=MARK+" "+kind+" "+digest(fdc)
    source=(d/"src/build.tcl").read_text()
    require(source.count("set src [file dirname [info script]]")==1 and
            source.count("add_constraint $src/io_v8.fdc")==1,"unrecognized PDS script")
    source=source.replace("set src [file dirname [info script]]",
                          "set here [file dirname [info script]]\n"
                          "set src [file normalize [file join $here .. src]]\n"
                          "puts {"+stamp+"}")
    source=source.replace("add_constraint $src/io_v8.fdc","add_constraint $here/panel.fdc")
    return {"panel.fdc":fdc,"run.tcl":source.encode("utf-8"),"profile.txt":kind.encode("ascii")},stamp


def inputs(d,kind=None):
    folder=d/NAME
    require(folder.resolve()==folder,"redirected profile")
    if kind is None:kind=(folder/"profile.txt").read_text(encoding="ascii")
    wanted,stamp=material(d,kind)
    actual={f.name:f.read_bytes() for f in folder.iterdir() if f.is_file() and f.resolve()==f}
    require(actual==wanted and len(list(folder.iterdir()))==len(wanted),"stale profile")
    return kind,stamp,actual


def prepare(run,kind):
    rec,_,_=board.verify(run,*board.address())
    d=board.project(run)
    require(board.LAYOUT in rec and board.evidence(d,rec)["engine"]=="verilator","panel proof")
    require(not any((d/k).exists() for k in ("build.log","status.log","prj_tasks",PROOF,NAME)),
            "use a new staged build")
    content,_=material(d,kind)
    folder=d/NAME
    folder.mkdir()
    for key,value in content.items():
        with (folder/key).open("xb") as f:f.write(value)
    print(inputs(d,kind)[1])


def confirm(d):
    """Independent physical validation. The normal gate still checks timing and pins."""
    build=(d/"build.log").read_text(errors="replace")
    stamps=re.findall("^"+MARK+" .*?$",build,re.M)
    if not (d/NAME).exists():
        require(not stamps and not (d/PROOF).exists(),"implementation profile missing")
        return None
    kind,stamp,actual=inputs(d)
    require(stamps==[stamp],"not the selected FDC")
    path=d/"prj_tasks"
    syn=path/"syn_1/synthesize/contest_board_v9.snr"
    snr=syn.read_text(errors="replace")
    rows=[[v.strip() for v in line.split("|")] for line in snr.splitlines() if line.startswith("|")]
    resources={}
    for role in probe.ROM_NAMES:
        patch=[r for r in rows if len(r)>7 and r[1].endswith("("+role+")")]
        require(len(patch)==1,"missing module "+role)
        lut,ff,lutm,apm,drm=map(float,patch[0][2:7])
        require(lut>0 and ff>0 and lutm==0 and apm==0 and drm==0,"non-logic panel table "+role)
        resources[role]=dict(lut=lut,ff=ff,drm=drm)
    routed=path/"pnr_1/place_route/contest_board_v9.ror"
    bit=path/"pnr_1/generate_bitstream/contest_board_v9.sbit"
    clocks=probe.clocks(routed.read_text(errors="replace"))
    if kind!="auto":require(clocks["sites"]==probe.SITE,"incorrect video PLL placement")
    files=(syn,routed,bit,d/"build.log",d/"assembly.json",d/board.EVIDENCE)
    require(all(f.resolve(strict=True)==f for f in files),"indirect evidence")
    require(all(f.stat().st_mtime_ns<bit.stat().st_mtime_ns for f in (d/NAME).iterdir()),
            "profile written after bitstream")
    return dict(run=d.name,profile=kind,logic=resources,clocks=clocks,
                inputs={k:digest(v) for k,v in actual.items()},
                outputs={f.relative_to(d).as_posix():digest(f.read_bytes()) for f in files},
                screen_verified=False,external_pass=None)


def gate(kind):
    import hdmi_guard_gate as regular
    cli=argparse.ArgumentParser()
    cli.add_argument("local")
    cli.add_argument("run")
    modes=cli.add_mutually_exclusive_group(required=True)
    for name in ("pre","save","program-check"):
        modes.add_argument("--"+name,action="store_true")
    a=cli.parse_args()
    require(a.run.startswith(kind+"_"),"wrong alias")
    d=board.project(a.run)
    if a.pre:
        if (d/NAME).exists():inputs(d)
        regular.main(kind)
        return
    checked=confirm(d)
    proof=d/PROOF
    if checked and a.program_check:
        require(proof.resolve(strict=True)==proof and json.loads(proof.read_bytes())==checked,
                "physical profile did not pass")
    regular.main(kind)
    if checked and a.save:
        require(confirm(d)==checked,"profile changed during validation")
        if proof.exists():
            require(proof.resolve()==proof and json.loads(proof.read_bytes())==checked,
                    "existing physical proof mismatch")
        else:
            with proof.open("xb") as f:f.write(board.dump(checked))
        print("PROFILE",checked["profile"],checked["clocks"],checked["logic"])


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("run")
    cli.add_argument("--prepare",choices=("auto","instance","instance_prim"))
    a=cli.parse_args()
    if a.prepare:prepare(a.run,a.prepare)
    else:print(json.dumps(confirm(board.project(a.run)),sort_keys=True))
