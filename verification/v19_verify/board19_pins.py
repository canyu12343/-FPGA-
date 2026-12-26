"""Offline DVP → PG200 → OSR1 and HDMI simulation. No sockets or cameras.

Reuse the 42 Hz five-clock DVP source and fault vectors. Compile one full
RTL model, including VTS pins, and two drivers (fixed VTS and modeled ACK).
Screens are sampled at the RGB bus before the DDR cells. Pin mapping and
actual falling/rising edge outputs have separate checks.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import os
from pathlib import Path
import subprocess

import board19_profile as profile
from stage_osr import check, sha, run_path, OUT, verify
import swift_pins as pins
import swift_acquire as acquire


SCRIPT = Path(__file__).resolve()
CONTROLS = ("-Wno-WIDTH", "-Wno-CASEINCOMPLETE", "-Wno-UNSIGNED", "-Wno-CMPCONST",
            "-Wno-UNUSED", "-Wno-UNOPTFLAT", "-Wno-DECLFILENAME", "-Wno-BLKSEQ",
            "-Wno-LATCH", "-Wno-PINMISSING")
CASES = (0, 5, 4, 1, 3, 6, 2, 7)


def home(d):
    check(d == run_path(d.name), "not a project")
    root = OUT / ("board19_pins_" + d.name[5:])
    check(root.resolve() == root, "indirect DVP fixture")
    return root


def raw(f):
    check(f.resolve(strict=True) == f and f.is_file(), "indirect input")
    return f.read_bytes()


def create(f, content):
    check(f.resolve() == f, "indirect output")
    with f.open("xb") as fp:
        fp.write(content)


def change(data, old, new, count=1):
    check(data.count(old) == count, "stimulus changed")
    return data.replace(old, new)


def model(d):
    profile.validate(d)
    manifest = verify(d)
    src = d / "src"
    files = {name: raw(src/name) for name in manifest["hdl"]
             if name.endswith((".v", ".vh", ".hex")) and name != pins.TOP}
    body = pins.wrapper(raw(src/pins.TOP))
    body = change(body, b"pix,prst,!key,video[26:3],video[2],video[1],video[0],",
                  b"pix,prst,!key,{r_out,g_out,b_out},de_out,hs_out,vs_out,")
    body = change(body, b"input clk,tx,pix,",
                  b"input i_ready,i_done,output o_cmd,o_eye,output [15:0] o_value,o_corrections, input clk,tx,pix,")
    body = change(body, b"wire vts_ready=1,vts_done=0,vts_failed=0;",
                  b"wire vts_ready=i_ready,vts_done=i_done,vts_failed=0;")
    body = change(body, b"assign o_vts_locked=vts_locked;", b"""assign o_vts_locked=vts_locked;
    assign o_cmd=vts_req;
    assign o_eye=vts_eye;
    assign o_value=vts_value;
    assign o_corrections=vts_app;""")
    # The wire packet is shorter by exactly two luma bytes per pixel.
    # Do not change DVP cadence, FIFO capacity, phase, deadlines or valid counts.
    driver = change(pins.rational_clock(), b"1494", b"1110", 2)
    driver = change(driver, b"1506", b"1122")
    files[pins.HARN] = body
    files["classic.cpp"] = change(driver, b"Camera left,right;",
                                   b"Camera left,right; d.i_ready=1; d.i_done=0;")
    files["servo.cpp"] = acquire.expand(driver)
    check(len(files) == 66 and files[pins.HARN].count(b"contest_path_v9 engine(") == 1,
          "incomplete DVP hierarchy")
    meta = dict(source=sha(raw(d/"assembly.json")), script=sha(raw(SCRIPT)),
                expected=pins.EXPECTED, inputs={n: sha(blob) for n, blob in files.items()},
                rate=float(pins.RATE), build_recipe=list(CONTROLS), hardware=False)
    return files, meta


def command(cmd, wd, env, log):
    with log.open("xb") as output:
        result = subprocess.run(cmd, cwd=wd, stdout=output, stderr=subprocess.STDOUT,
                                env=env, timeout=1800, creationflags=subprocess.CREATE_NO_WINDOW |
                                subprocess.BELOW_NORMAL_PRIORITY_CLASS)
    if result.returncode:
        raise RuntimeError(log.read_text(errors="replace")[-1024:])


def compile_model(d):
    files, manifest = model(d)
    work = home(d)
    src, obj = work / "src", work / "obj"
    work.mkdir()
    src.mkdir()
    obj.mkdir()
    for k, content in files.items():
        create(src/k, content)
    create(work/"trial.json", pins.dump(manifest))
    oss = Path(os.getenv("PG200_OSS", "D:/cerc01/oss-cad-suite"))
    mingw = Path(os.getenv("PG200_MINGW", "D:/computer/mingw64/bin"))
    vroot = oss/"share/verilator"
    inc = vroot/"include"
    env = dict(os.environ, PATH=os.pathsep.join([str(mingw), str(oss/"bin"), os.environ["PATH"]]),
               VERILATOR_ROOT=vroot.as_posix())
    rtl = sorted(src.glob("*.v"))
    print("Verilating", len(rtl), "RTL inputs", flush=True)
    command([oss/"bin/verilator_bin.exe", "--cc", "--Mdir", obj.as_posix(),
             "--top-module", "tb_dvp_v11", *CONTROLS, *(n.as_posix() for n in rtl)],
            src, env, work/"verilate.log")
    compiler = [mingw/"g++.exe", "-std=c++17", "-Wno-attributes", "-O2",
                "-I"+obj.as_posix(), "-I"+inc.as_posix(), "-I"+(inc/"vltstd").as_posix()]
    print("Compiling one shared model", flush=True)
    cpp = [inc/"verilated.cpp", inc/"verilated_threads.cpp", *sorted(obj.glob("*.cpp"))]
    check(len(cpp) >= 4 and len({p.stem for p in cpp}) == len(cpp), "invalid generated sources")
    command([*compiler, "-c", *cpp], obj, env, work/"compile.log")
    objects = [obj/(p.stem+".o") for p in cpp]
    binaries = {}
    for name in ("classic", "servo"):
        exe = obj/(name+".exe")
        command([*compiler, src/(name+".cpp"), *objects, "-lpsapi", "-o", exe],
                obj, env, work/(name+".log"))
        binaries[exe.name] = sha(raw(exe))
    create(work/"signed.json", pins.dump(binaries))
    print("PASS built", verify_model(d), flush=True)


def verify_model(d):
    files, manifest = model(d)
    work = home(d)
    check(raw(work/"trial.json") == pins.dump(manifest)
          and {p.name: raw(p) for p in (work/"src").iterdir()} == files, "DVP source changed")
    exe = {name: sha(raw(work/"obj"/name)) for name in ("classic.exe", "servo.exe")}
    check(raw(work/"signed.json") == pins.dump(exe), "DVP model changed")
    return exe


def execute(d, index, stimulus):
    t, phase, fault, row = pins.vectors()["rows"][index]["tv"]
    work = home(d)
    def launch(name, dest, number):
        target = work/dest
        check(target.resolve() == target, "indirect trial")
        target.mkdir()
        cmd = [work/"obj"/(name+".exe"), str(t), "5", str(phase), str(number), str(row)]
        with (target/"trace.txt").open("xb") as err, (target/"packets.bin").open("xb") as out:
            reply = subprocess.run(cmd, input=stimulus, cwd=work, stdout=out, stderr=err, timeout=5500,
                                   creationflags=subprocess.CREATE_NO_WINDOW |
                                   subprocess.BELOW_NORMAL_PRIORITY_CLASS)
        if dest == "refusal":
            refusal = raw(target/"trace.txt")
            check(reply.returncode != 0 and not raw(target/"packets.bin") and
                  b"ERROR 8192 1 1 1" in refusal and b"transport or camera state" in refusal
                  and b"FRAME " not in refusal, "missing out-of-lock rejection")
        elif reply.returncode != 0:
            raise RuntimeError(raw(target/"trace.txt")[-650:])
        print("DVP trial", dest, "complete", flush=True)
    if index == acquire.CASE:
        launch("classic", "refusal", fault)
        launch("servo", str(index), fault+acquire.OFFSET)
    else:
        launch("classic", str(index), fault)


def run(d, indices, jobs):
    start = verify_model(d)
    stimulus = pins.stimuli()
    with ThreadPoolExecutor(max_workers=jobs) as pool:
        list(pool.map(lambda i: execute(d, i, stimulus), indices))
    check(verify_model(d) == start, "source drift")


if __name__ == "__main__":
    arg = argparse.ArgumentParser(description=__doc__)
    arg.add_argument("run")
    arg.add_argument("--compile", action="store_true")
    arg.add_argument("--cases", type=int, choices=CASES, nargs="+")
    arg.add_argument("--jobs", type=int, choices=(1, 2), default=1)
    opt = arg.parse_args()
    directory = run_path(opt.run)
    if opt.compile:
        compile_model(directory)
    if opt.cases is not None:
        run(directory, opt.cases, opt.jobs)
    if not opt.compile and not opt.cases:
        print(verify_model(directory))
