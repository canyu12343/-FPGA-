"""Record real FIFO arrivals from the five-clock OSR1 synthetic model.

Sample every 48 committed pixels to recover both 192- and 240-pixel writes.
Use the MAC's integer counter at the first TX edge strictly after a write.
Never access a camera or network interface. No functional RTL changes.
"""
import argparse
import json
import os
from pathlib import Path
import subprocess

import board19_stream as stream
from board19_pins import change, check, raw, sha, create, OUT, run_path, home, command


def location(d):
    path = OUT/("board19_arrivals_"+d.name[5:])
    check(path.resolve() == path, "indirect result")
    return path


def recipe(d):
    source, data, targets, desc = stream.recipe(d)
    source = change(source, b"count==50", b"count==5")
    source = change(source, b"if(cs&&d.rstn&&ticks>START){", br'''
        if(cs&&d.rstn&&ticks>START){
            static unsigned samples=0;
            if(d.rootp->tb_dvp_v11__DOT__engine__DOT__outq__DOT__push){
                samples++;
                if(samples%48==0 || samples%307200==1)
                    std::fprintf(stderr,"WR %u %llu %llu\n",samples,
                        (unsigned long long)mac_clocks+unsigned(ct),(unsigned long long)d.o_mono_time);
            }
            if(d.rootp->tb_dvp_v11__DOT__engine__DOT__outq__DOT__commit)
                std::fprintf(stderr,"OK %u %llu %llu\n",samples,
                    (unsigned long long)mac_clocks+unsigned(ct),(unsigned long long)d.o_mono_time);''')
    source = change(source, b"if(cs)d.rstn=ticks>=SYS*40;", br'''
        if(ct && d.rstn && d.rootp->tb_dvp_v11__DOT__engine__DOT__outq__DOT__issue)
            std::fprintf(stderr,"TX %llu\n",(unsigned long long)mac_clocks);
        if(cs)d.rstn=ticks>=SYS*40;''')
    data = data[:5*2*640*480]
    desc["args"][1] = "5"
    desc.update(cases=5, driver=sha(source), stimulus=sha(data), checker=sha(raw(Path(__file__))))
    return source, data, targets, desc


def inspect(d):
    folder = location(d)
    source, _, _, info = recipe(d)
    check(source == raw(folder/"arrive.cpp"), "invalid driver")
    trace = raw(folder/"trace.txt")
    payload = raw(folder/"packets.bin")
    info.update(binary=sha(raw(folder/"arrive.exe")), trace=sha(trace), wire=sha(payload))
    check(json.loads(raw(folder/"fixture.json")) == info and payload == raw(home(d)/"0/packets.bin")
          and trace.count(b"WR ") == 32005 and trace.count(b"OK ") == 5
          and trace.count(b"TX ") == 8000 and b"TOTAL 5 8000 " in trace,
          "capture changed or missing FIFO events")
    return trace


def run(d):
    source, data, targets, info = recipe(d)
    wd = location(d)
    wd.mkdir()
    create(wd/"arrive.cpp", source)
    obj = home(d)/"obj"
    oss = Path(os.getenv("PG200_OSS", "D:/cerc01/oss-cad-suite"))
    mingw = Path(os.getenv("PG200_MINGW", "D:/computer/mingw64/bin"))
    inc = oss/"share/verilator/include"
    env = dict(os.environ, PATH=os.pathsep.join([str(mingw), str(oss/"bin"), os.environ["PATH"]]))
    cmd = [mingw/"g++.exe", "-std=c++17", "-Wno-attributes", "-O2", "-I"+obj.as_posix(),
           "-I"+inc.as_posix(), "-I"+(inc/"vltstd").as_posix(),
           wd/"arrive.cpp", *targets, "-lpsapi", "-o", wd/"arrive.exe"]
    command(cmd, wd, env, wd/"compile.log")
    print("Sampling TX starts and every 48th FIFO write", flush=True)
    with (wd/"packets.bin").open("xb") as output, (wd/"trace.txt").open("xb") as trace:
        result = subprocess.run([wd/"arrive.exe", *info["args"]], cwd=wd, env=env,
                                input=data, stdout=output, stderr=trace, timeout=1800,
                                creationflags=subprocess.CREATE_NO_WINDOW | subprocess.IDLE_PRIORITY_CLASS)
    info.update(binary=sha(raw(wd/"arrive.exe")), trace=sha(raw(wd/"trace.txt")), wire=sha(raw(wd/"packets.bin")))
    create(wd/"fixture.json", json.dumps(info, sort_keys=True, indent=2).encode())
    check(not result.returncode, "arrival observer failed")
    return inspect(d)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("run")
    p.add_argument("--simulate", action="store_true")
    a = p.parse_args()
    print(sha((run if a.simulate else inspect)(run_path(a.run))))
