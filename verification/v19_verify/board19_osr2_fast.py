"""Full-path accelerated camera experiment, intentionally simulation only.

The only RTL edit allowed in this disposable copy is the packet pacer
constant chosen by the independent cycle model. No sensor writes, FDC,
PDS project or SRAM image are generated. Five interior exposures are
observed while HREF and VSYNC continue for downstream drain.
"""
import argparse
import json
import os
from pathlib import Path
import subprocess
import zlib

import board19_sensor as src
import board19_sensor_slots as prior
import board19_osr2_pins as model
import board19_osr2_packets as packet
import board19_pacing as pace
from board19_packets import parse, optical
from board19_pins import change, command, check, create, raw, sha, OUT
from test_mac import np, wire

PERIOD = {89600000:1920,93600000:1840}
QUEUE = "contest_queue_v10.v"


def home(d,hz):
    folder = OUT/f"board19_osr2_fast_{d.name[5:]}_{hz}"
    check(folder.resolve()==folder,"indirect test directory")
    return folder


def recipe(base,d,hz):
    path = prior.location(base,hz)
    forecast = raw(path/"forecast.json")
    result = json.loads(forecast)
    check(prior.replay(base,d,hz)==result,"stale or changed forecast")
    gap = PERIOD[hz]
    check(result["predicted_osr2"]["period"]==gap,"different pacing forecast")
    original,stim,_,info = src.recipe(d,hz)
    check(result["failure"]==sha(raw(src.location(d,hz)/"trace.txt")),
          "missing overflow counterexample")
    files,record = model.rtl(d)
    units = {f:blob for f,blob in files.items() if f.endswith((".v",".vh",".hex"))}
    units[QUEUE] = change(files[QUEUE],b"parameter integer PERIOD=2160,",
                          f"parameter integer PERIOD={gap},".encode("ascii"))
    units["camera.cpp"] = change(original,b"gap<2160u",f"gap<{gap}u".encode("ascii"))
    check([p for p in units if p in files and files[p]!=units[p]]==[QUEUE] and
          len([p for p in units if p.endswith(".v")])>=60,"unexpected experiment delta")
    manifest = dict(parent=record["project"],normal=sha(raw(model.home(d)/"packets.json")),
                    forecast=sha(forecast),observed=result["failure"],trial=info,
                    period=gap,simulation=True,hardware=False,model=sha(raw(Path(__file__))),
                    files={p:sha(blob) for p,blob in units.items()},flags=list(model.CONTROLS))
    return units,stim,manifest


def simulate(base,d,hz):
    units,stim,manifest = recipe(base,d,hz)
    folder = home(d,hz)
    top,obj = folder/"src",folder/"obj"
    folder.mkdir()
    top.mkdir()
    obj.mkdir()
    for key,blob in units.items():
        create(top/key,blob)
    create(folder/"inputs.json",model.pins.dump(manifest))
    oss = Path(os.getenv("PG200_OSS","D:/cerc01/oss-cad-suite"))
    mingw = Path(os.getenv("PG200_MINGW","D:/computer/mingw64/bin"))
    vroot = oss/"share/verilator"
    inc = vroot/"include"
    env = dict(os.environ,PATH=os.pathsep.join([str(mingw),str(oss/"bin"),os.environ["PATH"]]),
               VERILATOR_ROOT=vroot.as_posix())
    print("Compile synthetic DVP",hz,"gap",PERIOD[hz],flush=True)
    command([oss/"bin/verilator_bin.exe","--cc","--Mdir",obj.as_posix(),"--top-module",
             "tb_dvp_v11",*model.CONTROLS,*(p.as_posix() for p in sorted(top.glob("*.v")))],
            top,env,folder/"verilate.log")
    exe = obj/"camera.exe"
    cpp = [inc/"verilated.cpp",inc/"verilated_threads.cpp",*sorted(obj.glob("*.cpp"))]
    check(len(cpp)>=4 and len(set(p.stem for p in cpp))==len(cpp),"invalid unit set")
    command([mingw/"g++.exe","-std=c++17","-Wno-attributes","-O2","-I"+obj.as_posix(),
             "-I"+inc.as_posix(),"-I"+(inc/"vltstd").as_posix(),*cpp,top/"camera.cpp",
             "-lpsapi","-o",exe],obj,env,folder/"compile.log")
    print("Run synthetic DVP",hz,flush=True)
    with (folder/"packets.bin").open("xb") as out,(folder/"trace.txt").open("xb") as err:
        proc = subprocess.run([exe,*manifest["trial"]["args"]],cwd=folder,input=stim,stdout=out,
                              stderr=err,env=env,timeout=3200,creationflags=subprocess.CREATE_NO_WINDOW |
                              subprocess.IDLE_PRIORITY_CLASS)
    result = dict(binary=sha(raw(exe)),code=proc.returncode,wire=sha(raw(folder/"packets.bin")),
                  trace=sha(raw(folder/"trace.txt")),inputs=sha(raw(folder/"inputs.json")))
    create(folder/"fixture.json",model.pins.dump(result))
    check(proc.returncode==0,str(raw(folder/"trace.txt")[-300:]))


def inspect(base,d,hz):
    units,_,manifest = recipe(base,d,hz)
    folder = home(d,hz)
    gap = PERIOD[hz]
    check({p.name:raw(p) for p in (folder/"src").iterdir()}==units and
          raw(folder/"inputs.json")==model.pins.dump(manifest),"changed RTL or test inputs")
    stream,trace = raw(folder/"packets.bin"),raw(folder/"trace.txt")
    result = dict(binary=sha(raw(folder/"obj/camera.exe")),code=0,wire=sha(stream),trace=sha(trace),
                  inputs=sha(raw(folder/"inputs.json")))
    check(raw(folder/"fixture.json")==model.pins.dump(result),"changed simulation")
    events = parse(trace)
    total, = events["TOTAL"]
    check(5<=total[0]<8 and total[1]>=6400 and total[1]*1366==total[2]==len(stream) and
          total[8:12]==[total[0],3,total[0],0] and total[13:]==[0,0] and
          events["POST"]==[[0,0,0,1,0]] and [e[0] for e in events["FRAME"][:5]]==list(range(4,9)),
          "loss, refusal or dropped frame")
    reference = model.home(d)/"0"
    before = parse(raw(reference/"trace.txt"))
    unique = lambda ev:list(dict.fromkeys(r[1] for r in ev["SCREEN"]))
    check(len(unique(before))==5 and unique(events)[:5]==unique(before) and
          total[12]==len(events["SCREEN"]),"different first five displayed images")
    mac = [p[0] for p in events["MAC"]]
    gaps = [b-a for a,b in zip(mac,mac[1:])]
    check(min(gaps)==gap and len(mac)==total[1] and 0<total[3]<=24 and max(total[4:6])<=1 and
          events["SLOT"]==[[min(gaps),max(gaps),0,len(gaps)]],"overflow or emergency pacing")
    captured = parse(raw(prior.location(base,hz)/"trace.txt"))
    seq = {k:[r for r in captured[k] if r[0]<=5*pace.FRAME] for k in ("WR","OK")}
    grants = pace.schedule(pace.boundaries(seq,240),1381,gap,26)
    check(len(grants)==6400 and [g+2 for g in grants]==mac[:6400],"forecast differs from RTL")
    check([e[1]-t for e,t in zip(events["TAIL"][:5],mac[1279:6400:1280],strict=True)]==[1366]*5,
          "wrong packet length")
    rows = np.frombuffer(stream,"u1").reshape(-1,1366)
    check(all(zlib.crc32(r[8:-4])==int.from_bytes(r[-4:],"little") for r in rows),"bad Ethernet CRC")
    control = np.frombuffer(raw(reference/"packets.bin"),"u1").reshape(5,1280,1366)
    maps,_ = optical(d)
    outputs = []
    for i,group in enumerate(rows[:6400].reshape(5,1280,1366)):
        baseline = control[i]
        check(np.array_equal(group[:,:82],baseline[:,:82]) and
              np.array_equal(group[:-1,82:-4],baseline[:-1,82:-4]) and
              np.array_equal(group[-1,146:-4],baseline[-1,146:-4]),
              "changed pixel, XYZ, confidence or header")
        pixels = packet.restore(group,maps)
        head = wire.HEAD.unpack_from(group[-1,50:])
        cert = wire.certificate(group[-1,82:146],pixels,head[6],head[8])
        t = events["PAIR"][i+3][3]
        check(cert["tick"]==t and zlib.crc32(pixels.tobytes())==head[9] and
              abs(t+cert["commit_ticks"]-events["FRAME"][i][1])<=4,
              "wrong certificate or full pixel CRC")
        outputs.append((cert["alert_ticks"],cert["commit_ticks"],events["TAIL"][i][2]-t))
    def rate(key,clk):
        return clk*4/(events[key][4][1]-events[key][0][1])
    peak = [max(x)*1000/src.SYSTEM for x in zip(*outputs)]
    return dict(src.budget(d,hz),fixture=sha(raw(folder/"fixture.json")),gap=gap,
                observed=5,consecutive_images=5,exact_grants=6400,emergency=0,fifo=total[3],
                line_peak=max(total[4:6]),raw_peak=total[6],wait=events["WAIT"][0][1],
                burst_100us=pace.burst(mac,100000),burst_1ms=pace.burst(mac,1000000),
                commit_fps=rate("FRAME",src.SYSTEM),mac_fps=rate("TAIL",src.NET),
                max_alert_ms=peak[0],max_commit_ms=peak[1],max_tail_ms=peak[2])


if __name__=="__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("osr1")
    p.add_argument("osr2")
    p.add_argument("--hz",type=int,choices=PERIOD,nargs="+",default=list(PERIOD))
    p.add_argument("--simulate",action="store_true")
    p.add_argument("--seal",action="store_true")
    opt = p.parse_args()
    base = prior.run_path(opt.osr1)
    target = model.run_path(opt.osr2)
    packet.verify(target)
    for hz in opt.hz:
        if opt.simulate:
            simulate(base,target,hz)
        report = inspect(base,target,hz)
        path = home(target,hz)/"capacity.json"
        record = model.pins.dump(report)
        if opt.seal:
            create(path,record)
        check(record==raw(path),"stale experiment output")
        print(sha(record),report,flush=True)
