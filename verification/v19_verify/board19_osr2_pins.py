"""Asynchronous OSR2 test for five clock domains. Keep existing DVP faults."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import os
from pathlib import Path
import subprocess

from board19_pins import (OUT, CONTROLS, CASES, command, change, check, create, raw, sha, pins, acquire)
from stage_osr2 import run_path, verify


def home(d):
    check(d == run_path(d.name), "invalid project")
    folder = OUT/("board19_osr2_pins_"+d.name[5:])
    check(folder.resolve() == folder, "indirect OSR2 fixture")
    return folder


def rtl(d):
    m = verify(d)
    files = {n:raw(d/"src"/n) for n in m["hdl"] if n.endswith((".v",".vh",".hex")) and n != pins.TOP}
    body = pins.wrapper(raw(d/"src"/pins.TOP))
    body = change(body, b"pix,prst,!key,video[26:3],video[2],video[1],video[0],",
                  b"pix,prst,!key,{r_out,g_out,b_out},de_out,hs_out,vs_out,")
    body = change(body, b"input clk,tx,pix,",
                  b"input i_ready,i_done,output o_cmd,o_eye,output [15:0] o_value,o_corrections, input clk,tx,pix,")
    body = change(body, b"wire vts_ready=1,vts_done=0,vts_failed=0;",
                  b"wire vts_ready=i_ready,vts_done=i_done,vts_failed=0;")
    files[pins.HARN] = change(body, b"assign o_vts_locked=vts_locked;", b"""assign o_vts_locked=vts_locked;
    assign o_cmd=vts_req;
    assign o_eye=vts_eye;
    assign o_value=vts_value;
    assign o_corrections=vts_app;""")
    # Retain the DVP, timeout, cancellation, VTS and full data-order checks.
    cpp = change(pins.rational_clock(), b"1494", b"1366", 2)
    for old, new, n in ((b"1506", b"1378", 1), (b"1744u", b"2160u", 1),
                        (b"*1600", b"*1280", 2), (b"?1599:0", b"?1279:0", 1)):
        cpp = change(cpp, old, new, n)
    cpp = change(cpp, b"prev_mac=mac_clocks;octets=0;", br'''std::fprintf(stderr,"MAC %llu\n",(unsigned long long)mac_clocks);
                        prev_mac=mac_clocks;octets=0;''')
    files["classic.cpp"] = change(cpp, b"Camera left,right;", b"Camera left,right; d.i_ready=1; d.i_done=0;")
    files["servo.cpp"] = acquire.expand(cpp)
    check(len(files) == 67 and body.count(b"contest_path_v9 engine(") == 1, "incomplete design")
    record = dict(inputs={n:sha(b) for n,b in files.items()}, script=sha(raw(Path(__file__))),
                  flags=list(CONTROLS), project=sha(raw(d/"assembly.json")), reference=pins.EXPECTED,
                  clock_hz=float(pins.RATE), physical=False)
    return files, record


def audited(d):
    folder = home(d)
    files, record = rtl(d)
    check(raw(folder/"trial.json") == pins.dump(record)
          and {p.name:raw(p) for p in (folder/"src").iterdir()} == files, "changed RTL, driver or input")
    hashes = {name:sha(raw(folder/"obj"/name)) for name in ("classic.exe", "servo.exe")}
    check(raw(folder/"signed.json") == pins.dump(hashes), "changed binaries")
    return hashes


def compile_model(d):
    files, record = rtl(d)
    wd = home(d)
    src, obj = wd/"src", wd/"obj"
    wd.mkdir()
    src.mkdir()
    obj.mkdir()
    for name, data in files.items():
        create(src/name, data)
    create(wd/"trial.json", pins.dump(record))
    oss = Path(os.getenv("PG200_OSS", "D:/cerc01/oss-cad-suite"))
    mingw = Path(os.getenv("PG200_MINGW", "D:/computer/mingw64/bin"))
    vroot = oss/"share/verilator"
    inc = vroot/"include"
    env = dict(os.environ, PATH=os.pathsep.join([str(mingw), str(oss/"bin"), os.environ["PATH"]]),
               VERILATOR_ROOT=vroot.as_posix())
    units = sorted(src.glob("*.v"))
    print("OSR2 Verilator", len(units), "RTL files", flush=True)
    command([oss/"bin/verilator_bin.exe", "--cc", "--Mdir", obj.as_posix(),
             "--top-module", "tb_dvp_v11", *CONTROLS, *(n.as_posix() for n in units)],
            src, env, wd/"verilate.log")
    cc = [mingw/"g++.exe", "-std=c++17", "-Wno-attributes", "-O2",
          "-I"+obj.as_posix(), "-I"+inc.as_posix(), "-I"+(inc/"vltstd").as_posix()]
    cpp = [inc/"verilated.cpp", inc/"verilated_threads.cpp", *sorted(obj.glob("*.cpp"))]
    check(len(cpp) >= 4 and len({p.stem for p in cpp}) == len(cpp), "invalid generated sources")
    command([*cc, "-c", *cpp], obj, env, wd/"compile.log")
    outputs = [obj/(p.stem+".o") for p in cpp]
    exes = {}
    for name in ("classic", "servo"):
        path = obj/(name+".exe")
        command([*cc, src/(name+".cpp"), *outputs, "-lpsapi", "-o", path],
                obj, env, wd/(name+".log"))
        exes[path.name] = sha(raw(path))
    create(wd/"signed.json", pins.dump(exes))
    print("PASS built", audited(d), flush=True)


def execute(d, index, stimulus):
    t, phase, damage, row = pins.vectors()["rows"][index]["tv"]
    wd = home(d)

    def launch(binary, name, fault):
        dest = wd/name
        check(dest.resolve() == dest, "indirect test")
        dest.mkdir()
        args = [wd/"obj"/(binary+".exe"), str(t), "5", str(phase), str(fault), str(row)]
        with (dest/"trace.txt").open("xb") as err, (dest/"packets.bin").open("xb") as out:
            p = subprocess.run(args, cwd=wd, input=stimulus, stdout=out, stderr=err,
                               timeout=7200, creationflags=subprocess.CREATE_NO_WINDOW |
                               subprocess.IDLE_PRIORITY_CLASS)
        if name == "refusal":
            log = raw(dest/"trace.txt")
            check(p.returncode != 0 and b"ERROR 8192 1 1 1" in log and b"FRAME " not in log
                  and b"transport or camera state" in log and not raw(dest/"packets.bin"),
                  "out-of-lock stream")
        elif p.returncode:
            raise RuntimeError(raw(dest/"trace.txt")[-480:])
        print("OSR2 complete", name, flush=True)
    if index == acquire.CASE:
        launch("classic", "refusal", damage)
        launch("servo", str(index), damage+acquire.OFFSET)
    else:
        launch("classic", str(index), damage)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("run")
    p.add_argument("--compile", action="store_true")
    p.add_argument("--cases", type=int, choices=CASES, nargs="+")
    p.add_argument("--jobs", type=int, choices=[1,2], default=1)
    opt = p.parse_args()
    d = run_path(opt.run)
    if opt.compile:
        compile_model(d)
    initial = audited(d)
    if opt.cases:
        source = pins.stimuli()
        with ThreadPoolExecutor(max_workers=opt.jobs) as pool:
            list(pool.map(lambda i:execute(d, i, source), opt.cases))
        check(audited(d) == initial, "changed inputs during simulation")
    print(initial)
