"""Measure accelerated-source slot arrivals and evaluate OSR2 pacing.

Use the preexisting OSR1 compiled model as a nonblocking tap. The resulting
time series must reproduce every original OSR1 grant and every OSR2 grant
up to the observed OSR2 overflow. Candidate schedules are predictions only.
"""
import argparse
import json
import math
import os
from pathlib import Path
import subprocess
import zlib

import board19_arrivals as history
import board19_pacing as pace
import board19_sensor as source
from board19_pins import command, create, check, raw, change, sha, OUT, home, run_path
from board19_packets import parse, optical, unpack
from test_mac import np, wire


def location(d, hz):
    path = OUT/("board19_sensor_slots_"+d.name[5:]+"_"+str(hz))
    check(path.resolve() == path,"indirect test directory")
    return path


def recipe(d, hz):
    cpp, stim, targets, info = history.recipe(d)
    clocks = (source.SYSTEM,source.NET,source.HDMI,hz)
    scale = math.lcm(*clocks)
    while scale//hz < 120_000:
        scale *= 10
    line = "SYS={},TX={},PIX={},DVP={};".format(*(scale//f for f in clocks))
    cpp = change(cpp,b"SYS=539000,TX=116424,PIX=196000,DVP=185625; // 14553000/27,125,74.25,78.4",
                 line.encode("ascii"))
    cpp = change(cpp,b"count==5",b"count==8")
    cpp = change(cpp,b"if(done==target)after=",b"if(done==5)after=")
    cpp = change(cpp,b"done==target&&packets>=target*1600&&video.fields>=after+2",
                 b"done>=5&&packets>=8000&&!active&&video.fields>=after+2")
    cpp = change(cpp,b"!active && done==target&&d.o_ok",b"!active && done>=5 && done<8 && d.o_ok")
    cpp = change(cpp,b"packets>=firstInvalid && packets<=firstInvalid+(damage?1599:0)",
                 b"packets>=8000 && packets<=(done+1)*1600")
    cpp = change(cpp,b"video.fields>=done&&fflush",b"video.fields>=5&&video.fields+1>=done&&fflush")
    stim += stim[:3*2*640*480]
    info["args"][1] = "8"
    info.update(cases=8,observed=5,scale=scale,driver=sha(cpp),stimulus=sha(stim),
                hz=hz,monitor=sha(raw(Path(__file__))))
    return cpp,stim,targets,info


def capture(d,hz):
    cpp,stim,targets,info = recipe(d,hz)
    wd = location(d,hz)
    wd.mkdir()
    create(wd/"tap.cpp",cpp)
    obj = home(d)/"obj"
    oss = Path(os.getenv("PG200_OSS","D:/cerc01/oss-cad-suite"))
    mingw = Path(os.getenv("PG200_MINGW","D:/computer/mingw64/bin"))
    inc = oss/"share/verilator/include"
    env = dict(os.environ,PATH=os.pathsep.join([str(mingw),str(oss/"bin"),os.environ["PATH"]]))
    cmd = [mingw/"g++.exe","-std=c++17","-Wno-attributes","-O2",
           "-I"+obj.as_posix(),"-I"+inc.as_posix(),"-I"+(inc/"vltstd").as_posix(),
           wd/"tap.cpp",*targets,"-lpsapi","-o",wd/"tap.exe"]
    command(cmd,wd,env,wd/"compile.log")
    print("Recording arrivals",hz,flush=True)
    with (wd/"trace.txt").open("xb") as trace,(wd/"packets.bin").open("xb") as output:
        p = subprocess.run([wd/"tap.exe",*info["args"]],cwd=wd,env=env,input=stim,
                           stdout=output,stderr=trace,timeout=2700,
                           creationflags=subprocess.CREATE_NO_WINDOW | subprocess.IDLE_PRIORITY_CLASS)
    info.update(code=p.returncode,binary=sha(raw(wd/"tap.exe")),trace=sha(raw(wd/"trace.txt")),
                wire=sha(raw(wd/"packets.bin")))
    create(wd/"trial.json",json.dumps(info,sort_keys=True,indent=2).encode())
    check(not p.returncode,"slot observer failed")


def replay(d, target, hz):
    wd = location(d,hz)
    cpp,_,_,info = recipe(d,hz)
    trace,blob = raw(wd/"trace.txt"),raw(wd/"packets.bin")
    info.update(code=0,binary=sha(raw(wd/"tap.exe")),trace=sha(trace),wire=sha(blob))
    observed_trial = json.loads(raw(wd/"trial.json"))
    # The original reader assumed numeric text on the final FAIL line.
    # Accept that recorder only with the *identical* acquisition code and
    # exact full tap, compiler inputs, stimulus, binary, log and packet hashes.
    first = "d67eabd61cc07303f2c618956beb9ca2a10c9e160241a3083fe2bccb79ab1db7"
    if observed_trial["monitor"] == first:
        code = raw(Path(__file__)).split(b"def replay(")[0]
        check(sha(code)=="27673d2efdcdeda6e1bb38e8aa6a0fb43133852ef4d75c08e118ad44e45a23f4",
              "acquisition code changed")
        info["monitor"] = first
    check(info == observed_trial and cpp == raw(wd/"tap.cpp"),"modified observer")
    v = parse(trace)
    total, = v["TOTAL"]
    check(total[0]>=5 and total[3]<32 and total[11]==0 and v["POST"]==[[0,0,0,1,0]] and
          [e[0] for e in v["FRAME"][:5]]==list(range(4,9)),"unexpected frame loss")
    a = np.frombuffer(raw(home(d)/"0/packets.bin"),"u1").reshape(5,1600,1110)
    b = np.frombuffer(blob[:8000*1110],"u1").reshape(5,1600,1110)
    check(np.array_equal(a[:,:,:82],b[:,:,:82]) and np.array_equal(a[:,:,146:-4],b[:,:,146:-4]) and
          np.array_equal(a[:,:-1,82:146],b[:,:-1,82:146]),"changed depth or XYZ")
    maps,_ = optical(d)
    for i,rows in enumerate(b):
        f = unpack(rows,maps)
        h = wire.HEAD.unpack_from(rows[-1,50:])
        c = wire.certificate(rows[-1,82:146],f,h[6],h[8])
        check(c["tick"]==v["PAIR"][i+3][3] and zlib.crc32(f.tobytes()) == h[9] and
              all(zlib.crc32(r[8:-4]) == int.from_bytes(r[-4:],"little") for r in rows),
              "timestamp, FCS or CRC changed")
    seq = {k:[x for x in v[k] if x[0] <= 5*pace.FRAME] for k in ("WR","OK")}
    seq["TX"] = v["TX"][:8000]
    check(len(seq["WR"])==32005 and len(seq["OK"])==5,"missing write times")
    ref = pace.score(seq,192,1744,4)
    observed = source.location(target,hz)
    record = json.loads(raw(observed/"fixture.json"))
    failure = raw(observed/"trace.txt")
    check(record["code"] and record["trace"]==sha(failure) and b"BUSY 32 " in failure and
          b"ERROR 12 " in failure and record["scale"]==info["scale"] and record["args"]==info["args"] and
          record["stimulus"]==info["stimulus"],"missing same-input OSR2 failure")
    lines = failure.splitlines()
    check(lines[-1].startswith(b"FAIL ") and lines[-1].endswith(b" transport or camera state")
          and lines[-2]==b"ERROR 12 3 1 5" and lines[-3].startswith(b"BUSY 32 1 1 19207 "),
          "unexpected terminal failure")
    mac = [r[0] for r in parse(b"\n".join(lines[:-1]))["MAC"]]
    forecast = pace.schedule(pace.boundaries(seq,240),1381,2160,26)
    check(len(mac)>1000 and [t+2 for t in forecast[:len(mac)]]==mac,"OSR2 prior grants disagree")
    rates = [pace.score(seq,240,p) for p in range(1700,2033,4)]
    acceptable = [row for row in rates if row["peak"]<=24]
    chosen = max(acceptable,key=lambda r:r["period"])
    verified = pace.score(seq,240,chosen["period"],26)
    check(not verified["short"] and verified["peak"]<=24,"pacing headroom")
    return dict(measured_source_hz=hz,exposures=5,actual_osr1=ref,osr2_pre_failure_matches=len(mac),
                failure=record["trace"],predicted_osr2=verified,uniform=rates,hardware=False,
                control_fifo=total[3],raw_peak=total[6],line_peak=max(total[4:6]),
                max_wait=v["WAIT"][0][1],trial=sha(raw(wd/"trial.json")),
                reader=sha(raw(Path(__file__))),model=sha(raw(Path(pace.__file__))))


if __name__=="__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("osr1")
    p.add_argument("osr2")
    p.add_argument("--hz",type=int,nargs="+",default=[89600000,93600000],
                   choices=[89600000,93600000,94400000])
    p.add_argument("--capture",action="store_true")
    p.add_argument("--seal",action="store_true")
    args = p.parse_args()
    base = run_path(args.osr1)
    target = source.model.run_path(args.osr2)
    for hz in args.hz:
        if args.capture:
            capture(base,hz)
            continue
        result = replay(base,target,hz)
        file = location(base,hz)/"forecast.json"
        if args.seal:
            create(file,json.dumps(result,sort_keys=True,indent=2).encode())
        check(result==json.loads(raw(file)),"changed slot estimate")
        result.pop("uniform")
        print(result)
