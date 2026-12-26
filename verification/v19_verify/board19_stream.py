"""Exercise continuous capture past the first live 60-scan HUD interval.

Link against the exact Verilated whole-engine model. The only driver changes
are the larger input count and read-only counters. Use the five synthetic
pin-test scenes ten times, never a device or saved camera footage.
"""
import argparse
import json
import os
from pathlib import Path
import subprocess

import board19_pins as model
from board19_pins import create, change, check, raw, sha, run_path, OUT

REPEAT = 10
COUNT = REPEAT*5


def location(d):
    folder = OUT/("board19_stream_"+d.name[5:])
    check(folder.resolve() == folder, "indirect stream path")
    return folder


def driver(d):
    cpp = raw(model.home(d)/"src/classic.cpp")
    cpp = change(cpp, b"count<=12", b"count=="+str(COUNT).encode("ascii"))
    cpp = change(cpp, b'#include "Vtb_dvp_v11.h"', b'''#include "Vtb_dvp_v11.h"
#include "Vtb_dvp_v11___024root.h"
#define VIEW(name) rootp->tb_dvp_v11__DOT__engine__DOT__preview__DOT__##name
#define HUD(name) rootp->tb_dvp_v11__DOT__engine__DOT__preview__DOT__hud__DOT__ribbon__DOT__##name''')
    cpp = change(cpp, b"if(cp)video.read(d);", br'''if(cp){
                if(!d.VIEW(x)&&!d.VIEW(y)&&d.VIEW(live)){
                    std::fprintf(stderr,"BANK %u %u %u %u %u %u %u %llu\n",
                        unsigned(d.VIEW(ack)), unsigned(d.o_published), unsigned(d.HUD(scans)),
                        unsigned(d.HUD(count)), unsigned(d.HUD(rate_ok)), unsigned(d.HUD(rate)),
                        unsigned(d.o_live), (unsigned long long)d.o_mono_time);
                    std::fflush(stderr);
                }
                video.read(d);
            }''')
    cpp = change(cpp, b"packets++;active=false;", br'''packets++;active=false;
                    if(packets%1600==0) std::fprintf(stderr,"TAIL %u %llu %llu\n",
                        packets/1600,(unsigned long long)mac_clocks,(unsigned long long)d.o_mono_time);''')
    return cpp


def recipe(d):
    model.verify_model(d)
    wd = model.home(d)
    source = driver(d)
    cpp = sorted((wd/"obj").glob("*.cpp"))
    targets = [wd/"obj"/(n+".o") for n in ("verilated", "verilated_threads", *(p.stem for p in cpp))]
    check(len(targets) >= 6 and len(targets) == len(set(targets)), "missing model objects")
    names = [wd/"trial.json", wd/"signed.json", *(wd/"obj").glob("*.h"), *cpp, *targets]
    data = model.pins.stimuli()*REPEAT
    skew, phase, fault, row = model.pins.vectors()["rows"][0]["tv"]
    check(not fault and not row, "damaged fixture")
    args = [str(k) for k in (skew, COUNT, phase, 0, 0)]
    return source, data, targets, dict(run=d.name, args=args, synthetic=True, run_on_board=False,
                                       inputs={p.name:sha(raw(p)) for p in names}, cases=COUNT,
                                       driver=sha(source), stimulus=sha(data), script=sha(raw(Path(__file__))))


def run(d):
    source, data, targets, manifest = recipe(d)
    folder = location(d)
    folder.mkdir()
    create(folder/"stream.cpp", source)
    obj = model.home(d)/"obj"
    oss = Path(os.getenv("PG200_OSS", "D:/cerc01/oss-cad-suite"))
    mingw = Path(os.getenv("PG200_MINGW", "D:/computer/mingw64/bin"))
    inc = oss/"share/verilator/include"
    env = dict(os.environ, PATH=os.pathsep.join([str(mingw), str(oss/"bin"), os.environ["PATH"]]))
    cmd = [mingw/"g++.exe", "-std=c++17", "-Wno-attributes", "-O2",
           "-I"+obj.as_posix(), "-I"+inc.as_posix(), "-I"+(inc/"vltstd").as_posix(),
           folder/"stream.cpp", *targets, "-lpsapi", "-o", folder/"stream.exe"]
    model.command(cmd, folder, env, folder/"compile.log")
    manifest["binary"] = sha(raw(folder/"stream.exe"))
    create(folder/"trial.json", model.pins.dump(manifest))
    print("Running", COUNT, "synthetic exposures at", float(model.pins.RATE), flush=True)
    with (folder/"packets.bin").open("xb") as output, (folder/"trace.txt").open("xb") as trace:
        result = subprocess.run([folder/"stream.exe", *manifest["args"]], cwd=folder, env=env,
                                input=data, stdout=output, stderr=trace, timeout=5500,
                                creationflags=subprocess.CREATE_NO_WINDOW | subprocess.IDLE_PRIORITY_CLASS)
    check(result.returncode == 0, str(raw(folder/"trace.txt")[-350:]))
    return validate(d)


def validate(d):
    source, _, _, manifest = recipe(d)
    folder = location(d)
    manifest["binary"] = sha(raw(folder/"stream.exe"))
    check(source == raw(folder/"stream.cpp") and raw(folder/"trial.json") == model.pins.dump(manifest),
          "stream model changed")
    record = raw(folder/"trace.txt")
    check(b"TOTAL " in record and record.count(b"FRAME ") == COUNT and record.count(b"TAIL ") == COUNT
          and b"ERROR " not in record and (folder/"packets.bin").stat().st_size == COUNT*1600*1110,
          "stream not complete")
    return sha(record)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("run")
    p.add_argument("--simulate", action="store_true")
    args = p.parse_args()
    print((run if args.simulate else validate)(run_path(args.run)))
