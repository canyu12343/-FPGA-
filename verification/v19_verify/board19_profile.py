"""Pin OSR1 to the exact V17 ROM style, PLL placement and board constraints.

No programming or network operations. The top-level source build.tcl alone
does not contain the panel implementation overrides. Bare routes cannot pass.
"""
import argparse
import json
from pathlib import Path
from stage_osr import ROOT, BASE, check, run_path, sha, verify
from test_mac import verify_test
import detail_panel
import panel_route_profile


PARENT = ROOT / ".sim_out/pds_v10" / BASE
NAME = "panel_implementation"
PROFILE = {
    "panel.fdc": "a4fcfaa4a01f904f5bac8d474569f31331feda961109e572e0dafdc67a4ced13",
    "profile.txt": "5e8c03a94c7835b87dd82c690f9f85c08592ef7433aa141ceaacb36a9f4da434",
    "run.tcl": "14db355985427d45467ddb79b2adc753dfa8d43726bb83ef230bfe2dde8044cf",
}
STAMP = panel_route_profile.MARK + " instance " + PROFILE["panel.fdc"]


def expected(d):
    verify(d)
    verify_test(d)
    detail_panel.verify(PARENT)
    kind, stamp, files = panel_route_profile.inputs(PARENT)
    check(kind == "instance" and stamp == STAMP and {n: sha(b) for n, b in files.items()} == PROFILE,
          "V17 panel profile drift")
    check((d/"src/io_v8.fdc").read_bytes() == (PARENT/"src/io_v8.fdc").read_bytes()
          and files["panel.fdc"].startswith((d/"src/io_v8.fdc").read_bytes()+b"\n"),
          "unexpected board constraints")
    return files


def validate(d, prepare=False):
    files = expected(d)
    panel = d / NAME
    check(panel.resolve() == panel, "indirect implementation directory")
    if prepare:
        check(not any((d/k).exists() for k in ("prj_tasks", NAME, "status.log", "build.log",
                                               "contest_board_v9.pds")), "fresh OSR1 project required")
        panel.mkdir()
        for key, value in files.items():
            with (panel/key).open("xb") as out:
                out.write(value)
    check({p.name for p in panel.iterdir()} == set(files), "unknown profile files")
    for key, value in files.items():
        f = panel/key
        check(f.resolve(strict=True) == f and f.read_bytes() == value, "profile changed "+key)
    return dict(profile="instance", stamp=STAMP, files=PROFILE)


if __name__ == "__main__":
    arg = argparse.ArgumentParser(description=__doc__)
    arg.add_argument("run")
    arg.add_argument("--prepare", action="store_true")
    opts = arg.parse_args()
    print(json.dumps(validate(run_path(opts.run), opts.prepare), sort_keys=True))
