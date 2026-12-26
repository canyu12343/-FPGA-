"""Re-run the existing OSR2 checks on an independent Guard42 project.

The baseline was already sealed. To keep its hashes stable, instantiate
its checkers under distinct module names in a fresh local directory. Only
their import lines change, to bind the stricter Guard42 staging checks.
No check, compiler flag, source filter or numerical comparison is removed.
"""
import argparse
import json
from pathlib import Path
import re
import subprocess
import sys

from board19_pins import raw, create, check, sha
from stage_osr2_guard import run_path, verify, OUT

HERE = Path(__file__).resolve().parent
ROLES = dict(mac="test_osr2",profile="board19_osr2_profile",io="board19_osr2_io",
             pins="board19_osr2_pins",packets="board19_osr2_packets",audit="board19_osr2_gate")
DISPATCH = """import importlib,runpy,sys
sys.path[:0]=sys.argv[1:3]
module=sys.argv[3]
sys.argv=sys.argv[3:]
if module=='guard42_board19_osr2_gate':
    backend=importlib.import_module(module)
    sys.stdout.buffer.write(backend.audit(backend.run_path(sys.argv[1])))
else:
    runpy.run_module(module,run_name="__main__")
"""


def location(d,kind):
    check(run_path(d.name)==d,"wrong experiment directory")
    folder = OUT/("board19_osr2_"+kind+"_"+d.name[5:])
    check(folder.resolve()==folder,"indirect output")
    return folder


def home(d):
    return location(d,"pins")


def suite(d,prepare=False):
    manifest = verify(d)
    library = location(d,"tools")
    names = {n:"guard42_"+n for n in ROLES.values()}
    names["stage_osr2"] = "stage_osr2_guard"
    files = {"tb_osr2.sv":raw(HERE/"tb_osr2.sv")}
    inputs = {}
    for key in ROLES.values():
        src = raw(HERE/(key+".py"))
        inputs[key] = sha(src)
        def bind(match):
            mod = match[2].decode("ascii")
            return match[1]+names.get(mod,mod).encode("ascii")
        body = re.sub(rb"^((?:import|from) )([a-zA-Z0-9_]+)\b",bind,src,flags=re.M)
        check(body!=src and b"stage_osr2_guard" in body,"unexpected dependency in "+key)
        files[names[key]+".py"] = body
    stamp = dict(run=manifest["run"],checkers=inputs,
                 bound={k:sha(v) for k,v in files.items()},
                 dispatcher=sha(raw(Path(__file__))),stage=manifest["generator"])
    files["inputs.json"] = json.dumps(stamp,sort_keys=True,indent=2).encode("ascii")
    if prepare:
        library.mkdir()
        for name,blob in files.items():
            create(library/name,blob)
    check({p.name:raw(p) for p in library.iterdir()}==files,"changed local checker or extra source")
    return sha(files["inputs.json"])


def worker(d,role,*args):
    token = suite(d)
    call = [sys.executable,"-I","-B","-X","utf8","-u","-c",DISPATCH,str(HERE),
            str(location(d,"tools")),"guard42_"+ROLES[role],d.name,*args]
    # Always run in an isolated interpreter. Project data do not enter
    # sys.path. Validate the complete local checker set before and after.
    result = subprocess.run(call,stdout=subprocess.PIPE if role=="audit" else None,
                            check=True,timeout=10800,creationflags=subprocess.CREATE_NO_WINDOW |
                            subprocess.BELOW_NORMAL_PRIORITY_CLASS)
    check(token==suite(d),"checks changed while running")
    return result.stdout


if __name__=="__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("run")
    p.add_argument("--prepare",action="store_true")
    p.add_argument("--simulate",action="store_true")
    p.add_argument("--jobs",type=int,choices=[1,2],default=1)
    p.add_argument("--seal",action="store_true")
    a = p.parse_args()
    d = run_path(a.run)
    print("Bound checks",suite(d,a.prepare),flush=True)
    if a.prepare:
        worker(d,"mac")
        worker(d,"profile","--prepare")
        worker(d,"io","--simulate")
    if a.simulate:
        worker(d,"pins","--compile","--cases","0","5","4","1","3","6","2","7","--jobs",str(a.jobs))
    if a.seal:
        worker(d,"packets","--seal")
