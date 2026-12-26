"""Require the V17 placement recipe and all-ordinal OSR2 packet trial."""
import argparse
import json

import board19_profile as base
from board19_pins import check, create, raw, sha
from stage_osr2 import run_path, verify
from test_osr2 import verify_test


def validate(d, prepare=False):
    design = verify(d)
    packet = verify_test(d)
    base.detail_panel.verify(base.PARENT)
    kind, stamp, files = base.panel_route_profile.inputs(base.PARENT)
    check(kind == "instance" and stamp == base.STAMP and {n:sha(b) for n,b in files.items()} == base.PROFILE,
          "wrong reference PLL or ROM constraints")
    check(raw(d/"src/io_v8.fdc") == raw(base.PARENT/"src/io_v8.fdc") and
          files["panel.fdc"].startswith(raw(d/"src/io_v8.fdc")+b"\n"), "different package constraints")
    panel = d/base.NAME
    check(panel.resolve() == panel, "indirect profile")
    if prepare:
        check(not any((d/n).exists() for n in ("prj_tasks", base.NAME, "status.log", "build.log",
                                                "contest_board_v9.pds")), "new project required")
        panel.mkdir()
        for n,b in files.items():
            create(panel/n, b)
    check({p.name:raw(p) for p in panel.iterdir()} == files and packet["xyz"] == 12792 and
          design["packet_count"] == packet["packets"] == 1280, "stale OSR2 pin or MAC evidence")
    return dict(profile=kind, stamp=base.STAMP, files=base.PROFILE)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("run")
    ap.add_argument("--prepare", action="store_true")
    args = ap.parse_args()
    print(json.dumps(validate(run_path(args.run), args.prepare), sort_keys=True))
