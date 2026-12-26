"""Bind the existing extended OSR2 checks to a separate Guard42 project.

The production I2C master and PHY remain byte identical. The expected
camera startup controller digest is specific to this staged revision.
Every helper keeps its original limits and comparisons. Reproduce the
binding in a new folder, never in the previous project.
"""
import argparse
import json
from pathlib import Path
import subprocess
import sys

import board19_osr2_guard_pins as pins
from board19_osr2_guard_pins import home  # also used by the bound timing reader
from board19_osr2_guard_gate import inspect  # offline qualification, no adapter access
from board19_pins import raw, sha, change, check, create
from stage_osr2_guard import PARENT, INIT

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
CTRL = "159556ccb95bdc14c588aaa3609e69f4918b186794e249cd10997f35d181f1a1"
ROLES = dict(bus="board19_management",timing="board19_external",
             boundary="board19_test_external",stream="board19_osr2_stream")
DISPATCH = """import runpy,sys
sys.path[:0]=sys.argv[1:4]
sys.argv=sys.argv[4:]
runpy.run_module(sys.argv[0],run_name="__main__")
"""


def support(d,prepare=False):
    known = pins.suite(d)
    src = d/"src"
    check(sha(raw(src/INIT))==CTRL,"not the expected Guard42 SCCB revision")
    files = {}
    originals = {}
    for role,module in ROLES.items():
        data = raw(HERE/(module+".py"))
        originals[module] = sha(data)
        if role in ("timing","bus"):
            data = change(data,b"ROOT = Path(__file__).resolve().parents[2]",
                          b"from board19_osr2_guard_support import ROOT")
        if role=="bus":
            data = change(data,b"import stage_osr2 as two",b"import stage_osr2_guard as two")
            data = change(data,PARENT[INIT].encode("ascii"),CTRL.encode("ascii"))
        elif role=="timing":
            data = change(data,b"import board19_osr2_gate as two",
                          b"import board19_osr2_guard_support as two")
            data = change(data,b"import board19_management as bus",
                          b"import guard42_board19_management as bus")
        elif role=="boundary":
            data = change(data,b"import board19_external as timing",
                          b"import guard42_board19_external as timing")
        elif role=="stream":
            for part in ("pins","packets"):
                key = ("board19_osr2_"+part).encode("ascii")
                data = change(data,b"import "+key,b"import guard42_"+key)
        files["guard42_"+module+".py"] = data
    stamp = dict(run=d.name,workers=known,camera=CTRL,inputs=originals,
                 dispatcher=sha(raw(Path(__file__))),bound={k:sha(v) for k,v in files.items()})
    files["support.json"] = json.dumps(stamp,sort_keys=True,indent=2).encode("ascii")
    library = pins.location(d,"support")
    if prepare:
        library.mkdir()
        for filename,body in files.items():
            create(library/filename,body)
    check({p.name:raw(p) for p in library.iterdir()}==files,"changed supplemental checkers")
    return sha(files["support.json"])


def execute(d,role,previous=None,simulate=False,review=None,prepare=False):
    token = support(d,prepare)
    opts = []
    check((role=="stream")==bool(previous),"provide exactly one OSR1 reference for stream")
    check(not review or role=="timing" and not simulate,"review a previously sealed timing record")
    if role=="stream":
        opts = [previous,*(["--simulate","--seal"] if simulate else [])]
    elif role=="timing":
        opts = ["--seal"] if simulate else (["--review",review] if review else [])
    elif role=="bus":
        check(simulate,"bus test creates new digital evidence, specify --simulate")
    elif role=="boundary":
        check(not simulate,"boundary uses a sealed timing record")
    args = [sys.executable,"-I","-B","-X","utf8","-u","-c",DISPATCH,str(HERE),
            str(pins.location(d,"tools")),str(pins.location(d,"support")),
            "guard42_"+ROLES[role],d.name,*opts]
    print("Guard42",role,token,flush=True)
    subprocess.run(args,check=True,timeout=10800,creationflags=subprocess.CREATE_NO_WINDOW|
                   subprocess.BELOW_NORMAL_PRIORITY_CLASS)
    check(token==support(d),"reader changed during execution")


if __name__=="__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("run")
    p.add_argument("role",choices=ROLES)
    p.add_argument("--prepare",action="store_true")
    p.add_argument("--simulate",action="store_true")
    p.add_argument("--previous")
    p.add_argument("--review")
    a = p.parse_args()
    execute(pins.run_path(a.run),a.role,a.previous,a.simulate,a.review,a.prepare)
