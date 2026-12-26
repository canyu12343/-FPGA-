"""Isolate a shortened-HREF capacity test from deliberate input starvation.

The original finite fixture stops driving HREF yet continues VSYNC. At faster
rates the first empty exposure can trigger a correct cancellation before the
last two display scans. Keep the original failure. This separate synthetic
experiment measures five interior exposures while subsequent live inputs
continue. Do not use it to qualify sensor modes or replace the normal gate.
"""
import argparse
import json
import os
from pathlib import Path
import subprocess
import zlib

import board19_gap as lab
from board19_pins import change, check, raw, sha, create, OUT, run_path, home, command
from board19_packets import parse, optical, unpack
from test_mac import np, wire


def location(d, hts):
    path = OUT/("board19_window_"+d.name[5:]+"_"+str(hts))
    check(path.resolve() == path, "indirect result")
    return path


def recipe(d, hts):
    cpp, data, targets, info = lab.recipe(d, hts)
    # Keep three real continuation exposures (the first three synthetic
    # stimuli). Count all observed writes but end on a complete MAC packet.
    cpp = change(cpp, b"count==5", b"count==8")
    cpp = change(cpp, b"if(done==target)after=", b"if(done==5)after=")
    cpp = change(cpp, b"done==target&&packets>=target*1600&&video.fields>=after+2",
                 b"done>=5&&packets>=5*1600&&!active&&video.fields>=after+2")
    cpp = change(cpp, b"!active && done==target&&d.o_ok", b"!active && done>=5 && done<8 && d.o_ok")
    cpp = change(cpp, b"packets>=firstInvalid && packets<=firstInvalid+(damage?1599:0)",
                 b"packets>=8000 && packets<=(done+1)*1600")
    # The guard stream may have committed the next bank while the panel is
    # finishing scan five. Count no pending bank as displayed. Require all
    # five observed images by CRC and bound the lag to one bank.
    cpp = change(cpp, b"video.fields>=done&&fflush",
                 b"video.fields>=5&&video.fields+1>=done&&fflush")
    data += data[:3*2*640*480]
    info["args"][1] = "8"
    info.update(cases=8, observed=5, synthetic=True, guard_frames=3, driver=sha(cpp),
                stimulus=sha(data), window_checker=sha(raw(Path(__file__))))
    return cpp, data, targets, info


def inspect(d, hts):
    wd = location(d, hts)
    cpp, _, _, info = recipe(d, hts)
    original = lab.inspect(d, hts)
    check(not original["complete"] and "ERROR 2 4 9 9" in original["diagnostic"],
          "missing original empty-frame failure")
    trace = raw(wd/"trace.txt")
    data = raw(wd/"packets.bin")
    info.update(binary=sha(raw(wd/"window.exe")), trace=sha(trace), wire=sha(data))
    check(json.loads(raw(wd/"fixture.json")) == info and raw(wd/"window.cpp") == cpp,
          "changed continuous-input fixture")
    result = dict(synthetic=True, hardware=False, sensor_qualified=False, input_fps=info["input_fps"],
                  hts=hts, observed=5, reference_failure=original["manifest"],
                  fixture=sha(raw(wd/"fixture.json")))
    if b"TOTAL " not in trace:
        return dict(result, accepted=False, diagnostic=trace.decode("ascii").splitlines()[-8:])
    log = parse(trace)
    total, = log["TOTAL"]
    check(log["POST"] == [[0,0,0,1,0]] and total[0] >= 5 and 8000 <= total[1] <= 12800
          and total[8:12] == [total[0],3,total[0],0] and total[13:] == [0,0] and len(data) == total[1]*1110,
          "live source dropped a frame")
    check(data[:8000*1110] == raw(lab.location(d, hts)/"packets.bin"), "changed pre-stop output bytes")
    a = np.frombuffer(raw(home(d)/"0/packets.bin"), "u1").reshape(5,1600,1110)
    b = np.frombuffer(data[:8000*1110], "u1").reshape(5,1600,1110)
    check(np.array_equal(a[:,:,:82], b[:,:,:82]) and np.array_equal(a[:,:,146:-4], b[:,:,146:-4])
          and np.array_equal(a[:,:-1,82:146], b[:,:-1,82:146]), "different images, Q6 or XYZ")
    check(all(zlib.crc32(x[8:-4]) == int.from_bytes(x[-4:],"little") for x in b.reshape(-1,1110)),
          "MAC FCS")
    maps, _ = optical(d)
    for i, rows in enumerate(b):
        pixels = unpack(rows, maps)
        head = wire.HEAD.unpack_from(rows[-1,50:])
        cert = wire.certificate(rows[-1,82:146], pixels, head[6], head[8])
        check(cert["tick"] == log["PAIR"][i+3][3] and head[9] == zlib.crc32(pixels.tobytes()),
              "bad source time or pixel reconstruction")
    ref = parse(raw(home(d)/"0/trace.txt"))
    want = list(dict.fromkeys(x[1] for x in ref["SCREEN"]))
    displayed = []
    for _,crc,_ in log["SCREEN"]:
        if not displayed or displayed[-1] != crc:
            displayed.append(crc)
    check(displayed[:5] == want and [x[0] for x in log["FRAME"][:5]] == list(range(4,9)),
          "missed or corrupted live image")
    return dict(result, accepted=True, commit_fps=108e6/(log["FRAME"][4][1]-log["FRAME"][0][1]),
                tx_fps=500e6/(log["TAIL"][4][1]-log["TAIL"][0][1]), fifo=total[3],
                max_wait=log["WAIT"][0][1], pixel_count=5*640*480, additional_packets=total[1]-8000)


def run(d, hts):
    cpp, data, targets, info = recipe(d, hts)
    wd = location(d, hts)
    wd.mkdir()
    create(wd/"window.cpp", cpp)
    obj = home(d)/"obj"
    oss = Path(os.getenv("PG200_OSS", "D:/cerc01/oss-cad-suite"))
    mingw = Path(os.getenv("PG200_MINGW", "D:/computer/mingw64/bin"))
    inc = oss/"share/verilator/include"
    env = dict(os.environ, PATH=os.pathsep.join([str(mingw), str(oss/"bin"), os.environ["PATH"]]))
    cmd = [mingw/"g++.exe", "-std=c++17", "-Wno-attributes", "-O2", "-I"+obj.as_posix(),
           "-I"+inc.as_posix(), "-I"+(inc/"vltstd").as_posix(),
           wd/"window.cpp", *targets, "-lpsapi", "-o", wd/"window.exe"]
    command(cmd, wd, env, wd/"compile.log")
    print("Live synthetic HREF only", hts, info["input_fps"], flush=True)
    with (wd/"packets.bin").open("xb") as output, (wd/"trace.txt").open("xb") as trace:
        result = subprocess.run([wd/"window.exe", *info["args"]], cwd=wd, env=env, input=data,
                                stdout=output, stderr=trace, timeout=3600,
                                creationflags=subprocess.CREATE_NO_WINDOW | subprocess.IDLE_PRIORITY_CLASS)
    info.update(binary=sha(raw(wd/"window.exe")), trace=sha(raw(wd/"trace.txt")), wire=sha(raw(wd/"packets.bin")))
    create(wd/"fixture.json", json.dumps(info, sort_keys=True, indent=2).encode())
    row = inspect(d, hts)
    check((result.returncode == 0) == row["accepted"], "observer disagreement")
    create(wd/"report.json", json.dumps(row,sort_keys=True,indent=2).encode())
    return row


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("run")
    p.add_argument("--simulate", action="store_true")
    p.add_argument("--hts", type=int, choices=lab.HTS, nargs="+", default=lab.HTS)
    a = p.parse_args()
    for ht in a.hts:
        print((run if a.simulate else inspect)(run_path(a.run), ht), flush=True)
