"""Exercise the installed VTS feedback controller under Guard42.

The input is a scenario, not a measurement. Use the simulated SCCB wake
spacing and its negative as two of the cases. Apply the previously observed
half-HREF per VTS code conversion. Replies are ideal acknowledgments.
"""
import argparse
from contextlib import redirect_stdout
import io
import json
import os
from pathlib import Path
import re

import board19_osr2_guard_pins as pins
import board19_osr2_wake as wake
from board19_pins import check, raw, create, sha, command


def inputs(d):
    with redirect_stdout(io.StringIO()):
        wake.inspect(d, False)
    path = pins.location(d, "wake") / "wake.json"
    record = json.loads(raw(path))
    check(record["clock_hz"] == 27_000_000 and record["release_delta_ticks"] == 10059,
          "unexpected wake timing")
    top = raw(d / "src/contest_board_v9.v")
    for token in (b"vts_servo_fine_v9 #(.STALE_CYC(CLK_FREQ/5)) servo(",
                  b".enable(init_done && ae_locked)",b".cmd_eye(vts_eye),.cmd_value(vts_value)",
                  b".line_ok(line_ok),.pair_valid(pair_valid),.dt(pair_dt_cyc)"):
        check(top.count(token)==1,"servo enable, period or sign changed")
    sources = {"servo.v":raw(d / "src/vts_servo_fine_v9.v"),
               "tb.sv":raw(Path(__file__).with_name("tb_osr2_boot_servo.sv"))}
    return sources, sha(raw(path)), record["release_delta_ticks"]


def execute(d):
    folder = pins.location(d, "servo")
    sources, _, ticks = inputs(d)
    folder.mkdir()
    for name, data in sources.items():
        create(folder/name,data)
    oss = Path(os.getenv("PG200_OSS","D:/cerc01/oss-cad-suite"))
    env = dict(os.environ,PATH=os.pathsep.join([str(oss/"bin"),str(oss/"lib"),os.environ["PATH"]]))
    command([oss/"bin/iverilog.exe","-g2012","-s","tb_osr2_boot_servo","-o","sim.vvp",
             "servo.v","tb.sv"],folder,env,folder/"compile.log")
    command([oss/"bin/vvp.exe","sim.vvp",f"+WAKE={ticks}"],folder,env,folder/"events.txt")


def inspect(d,seal=False):
    folder = pins.location(d, "servo")
    sources, wake_sha, ticks = inputs(d)
    check(all(raw(folder/name)==blob for name,blob in sources.items()),"servo fixture changed")
    log = raw(folder/"events.txt").decode("ascii")
    check("ERROR" not in log and "FATAL" not in log and log.count("PASS SETS 92 MAX_CORR 62")==1,
          "incomplete phase sweep")
    cases = [list(map(int,l.split()[1:])) for l in log.splitlines() if l.startswith("WAKE ")]
    expected = []
    for a in (1305,1306):
        for b in (1305,1306):
            residual = ticks - sum((k*(a+b)+2)//4 for k in (8,7))
            expected.extend([a,b,s*ticks,s*residual,2,10] for s in (-1,1))
    check(cases==expected and len(re.findall(r"(?m)^WAKE ",log))==8,
          "incorrect phase, correction count or paired events")
    result = dict(run=d.name,wake=wake_sha,script=sha(raw(Path(__file__))),
                  files={f:sha(raw(folder/f)) for f in (*sources,"compile.log","sim.vvp","events.txt")},
                  cases=cases,sweep=92,max_corrections=62,assumes_half_href=True,
                  assumed_spacing_ticks=ticks,measured=False,external_pass=None)
    body = json.dumps(result,sort_keys=True,indent=2).encode("ascii")
    if seal:
        create(folder/"servo.json",body)
    check(raw(folder/"servo.json")==body,"servo evidence changed")
    return sha(body)


if __name__=="__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("run")
    p.add_argument("--simulate",action="store_true")
    opt = p.parse_args()
    target = pins.run_path(opt.run)
    if opt.simulate:
        execute(target)
    print("PASS digital phase controller, 92 cases including eight at wake spacing",
          inspect(target,opt.simulate))
