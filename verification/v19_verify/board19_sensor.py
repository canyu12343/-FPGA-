"""Assess faster synthetic DVP clocks with the sealed, unmodified OSR2 RTL.

No register commands, constraints or bitstream are generated.  A successful
result establishes downstream capacity at one stimulus, never OV5640 support.
"""
import argparse
from fractions import Fraction
import json
import math
import os
from pathlib import Path
import re
import subprocess
import zlib

import board19_osr2_pins as model
import board19_osr2_packets as packets
from board19_packets import parse, optical
from board19_pacing import burst
from board19_pins import OUT, change, create, check, command, raw, sha
from test_mac import np, wire

XTAL, SYSTEM, NET, HDMI = 24_000_000, 27_000_000, 125_000_000, 74_250_000
FREQ = {78_400_000: (3,98,2), 89_600_000: (3,56,1),
        93_600_000: (2,39,1), 94_400_000: (3,59,1)}
HTS, VTS = 1896, 984
ACTIVE = 5


def budget(d, hz):
    rom = raw(d/"src/ov5640_init_rom_v4.v")
    reg = {int(a,16):int(b,16) for a,b in re.findall(rb"24'h([\dA-Fa-f]{4})([\dA-Fa-f]{2})",rom)}
    expected = {0x3034:0x1a,0x3035:0x11,0x3036:98,0x3037:0x13,0x3108:1,0x4300:0x60,
                0x460c:0x22,0x3824:2,0x3814:0x31,0x3815:0x31,0x3820:0x47,0x3821:1}
    check(all(reg[k] == v for k,v in expected.items()), "changed PLL, sampling or pixel format")
    crop = [reg[r]*256+reg[r+1] for r in range(0x3800,0x3810,2)]
    check(crop == [0,4,2623,1947,640,480,HTS,VTS], "changed optical mode")
    pre, multi, root = FREQ[hz]
    # OV5640 product specification v2.01 sec. 2.5 and tables 7-1/7-2.
    # The vendor application note uses sysclk = VCO / sysdiv / pll_rdiv *
    # 2 / bit_div2x / sclk_rdiv. This mode has sysdiv 1, bit_div2x 5,
    # sclk_rdiv 2, manual DVP divider 2. Only characterize the arithmetic.
    vco = XTAL*multi//pre
    check(pre in (1,2,3,4,6,8) and 4 <= multi <= 127 and root in (1,2)
          and vco <= 800_000_000 and vco == hz*root*5 and hz < 96_000_000, "clock limit")
    rate = Fraction(hz, HTS*VTS)
    exposures = Fraction(HTS*(VTS-4)*1_000_000,hz)
    return dict(xtal_nominal=XTAL, vco_hz=vco, prediv=pre, multiplier=multi, pll_root=root,
                duty_and_launch_window_verified=False, sensor_qualified=False, synthetic=True,
                board=False, rom=sha(rom), unmodified_rom=True, trial_hz=hz, hts=HTS, vts=VTS,
                fps=float(rate), dvp_period_ps_floor=10**12//hz,
                headroom_ppm_to_96MHz=1_000_000*(96_000_000-hz)//hz,
                max_shutter_us=float(exposures),
                ac50_lines=hz//(100*HTS), ac60_lines=hz//(120*HTS),
                packets_per_second=float(rate*1280), link_mbps=float(rate*1280*(1366+12)*8/10**6),
                largest_uniform_period_ticks=int(NET/(1280*rate)),
                nominal_period_overbudget=1280*rate*2160>NET)


def location(d, hz):
    wd = OUT/("board19_sensor_"+d.name[5:]+"_"+str(hz))
    check(wd.resolve() == wd, "indirect output")
    return wd


def recipe(d, hz):
    model.audited(d)
    base = model.home(d)
    src = raw(base/"src/classic.cpp")
    clocks = (SYSTEM, NET, HDMI, hz)
    scale = math.lcm(*clocks)
    ratios = [scale//f for f in clocks]
    # Keep nonzero sub-cycle offsets under every timebase.
    while ratios[3] < 120_000:
        ratios = [v*10 for v in ratios]
        scale *= 10
    check(scale < 2**63, "timebase overflow")
    lines = "SYS={},TX={},PIX={},DVP={};".format(*ratios)
    src = change(src, b"SYS=539000,TX=116424,PIX=196000,DVP=185625; // 14553000/27,125,74.25,78.4",
                 lines.encode("ascii"))
    src = change(src, b"count<=12", b"count==8")
    # Continue HREF and VSYNC until the last measured scan completes.
    src = change(src, b"if(done==target)after=", b"if(done==5)after=")
    src = change(src, b"done==target&&packets>=target*1280&&video.fields>=after+2",
                 b"done>=5&&packets>=6400&&!active&&video.fields>=after+2")
    src = change(src, b"!active && done==target&&d.o_ok", b"!active && done>=5 && done<8 && d.o_ok")
    src = change(src, b"packets>=firstInvalid && packets<=firstInvalid+(damage?1279:0)",
                 b"packets>=6400 && packets<=(done+1)*1280")
    src = change(src, b"video.fields>=done&&fflush", b"video.fields>=5&&video.fields+1>=done&&fflush")
    src = change(src, b"packets++;active=false;", br'''packets++;active=false;
                    if(packets%1280==0) std::fprintf(stderr,"TAIL %u %llu %llu\n",
                        packets/1280,(unsigned long long)mac_clocks,(unsigned long long)d.o_mono_time);''')
    stim = model.pins.stimuli()
    stim += stim[:3*2*640*480]
    skew, phase, bad, row = model.pins.vectors()["rows"][0]["tv"]
    check(not bad and not row and len(stim) == 8*2*640*480, "incorrect stimulus")
    obj = base/"obj"
    generated = sorted(obj.glob("*.cpp"))
    targets = [obj/(tok+".o") for tok in ("verilated","verilated_threads",*(p.stem for p in generated))]
    inputs = [base/"signed.json",base/"trial.json",*obj.glob("*.h"),*generated,*targets]
    info = dict(budget(d,hz), args=[str(skew),"8",str(phase),"0","0"], scale=scale,
                ratios=ratios, driver=sha(src), stimulus=sha(stim), script=sha(raw(Path(__file__))),
                objects={f.name:sha(raw(f)) for f in inputs})
    return src, stim, targets, info


def simulate(d, hz):
    cpp, stim, targets, info = recipe(d, hz)
    folder = location(d,hz)
    folder.mkdir()
    create(folder/"trial.cpp",cpp)
    obj = model.home(d)/"obj"
    oss = Path(os.getenv("PG200_OSS", "D:/cerc01/oss-cad-suite"))
    mingw = Path(os.getenv("PG200_MINGW", "D:/computer/mingw64/bin"))
    inc = oss/"share/verilator/include"
    env = dict(os.environ, PATH=os.pathsep.join([str(mingw),str(oss/"bin"),os.environ["PATH"]]))
    cmd = [mingw/"g++.exe","-std=c++17","-Wno-attributes","-O2",
           "-I"+obj.as_posix(),"-I"+inc.as_posix(),"-I"+(inc/"vltstd").as_posix(),
           folder/"trial.cpp",*targets,"-lpsapi","-o",folder/"trial.exe"]
    command(cmd,folder,env,folder/"compile.log")
    print("Synthetic DVP",hz,"Hz",info["fps"],flush=True)
    with (folder/"packets.bin").open("xb") as out,(folder/"trace.txt").open("xb") as log:
        p = subprocess.run([folder/"trial.exe",*info["args"]],cwd=folder,env=env,input=stim,
                           stdout=out,stderr=log,timeout=3000,
                           creationflags=subprocess.CREATE_NO_WINDOW | subprocess.IDLE_PRIORITY_CLASS)
    trace = raw(folder/"trace.txt")
    info.update(binary=sha(raw(folder/"trial.exe")),code=p.returncode,trace=sha(trace),
                wire=sha(raw(folder/"packets.bin")))
    create(folder/"fixture.json",model.pins.dump(info))
    print(hz,trace.decode().splitlines()[-3:],flush=True)
    check(not p.returncode, "synthetic camera failed")


def inspect(d, hz):
    cpp, _, _, info = recipe(d,hz)
    folder = location(d,hz)
    output, events = raw(folder/"packets.bin"),raw(folder/"trace.txt")
    info.update(binary=sha(raw(folder/"trial.exe")),code=0,trace=sha(events),wire=sha(output))
    check(raw(folder/"fixture.json") == model.pins.dump(info) and cpp == raw(folder/"trial.cpp"),
          "fixture changed")
    reference = model.home(d)/"0"
    control = np.frombuffer(raw(reference/"packets.bin"),"u1").reshape(ACTIVE,1280,1366)
    a,b = parse(raw(reference/"trace.txt")),parse(events)
    total, = b["TOTAL"]
    check(ACTIVE <= total[0] < 8 and total[1] >= 6400 and total[2] == len(output) == total[1]*1366 and
          total[8:12] == [total[0],3,total[0],0] and total[13:] == [0,0] and 0 < total[3] < 32
          and b["POST"] == [[0,0,0,1,0]],"loss or unexpected refusal")
    scan_ids = lambda v:list(dict.fromkeys(s[1] for s in v["SCREEN"]))
    expected = scan_ids(a)
    check(len(expected) == ACTIVE and scan_ids(b) == expected and
          [q[0] for q in b["FRAME"][:ACTIVE]] == list(range(4,9)), "missed RGB scan or dropped capture")
    check([x[1] for x,y in zip(b["SCREEN"],b["SCREEN"][1:]) if x[1] != y[1]][:4] == expected[:4],
          "RGB image order")
    mac = [v[0] for v in b["MAC"]]
    gaps = [y-x for x,y in zip(mac,mac[1:])]
    early = sum(x < 2160 for x in gaps)
    check(min(gaps) >= 1378 and len(mac) == total[1]
          and b["SLOT"][0] == [min(gaps),max(gaps),early,len(gaps)-early],"packet spacing")
    maps,_ = optical(d)
    stream = np.frombuffer(output,"u1").reshape(-1,1366)
    check(all(zlib.crc32(row[8:-4]) == int.from_bytes(row[-4:],"little") for row in stream),"bad FCS")
    alert, commit, lag = [],[],[]
    pairs = {v[0]:v for v in b["PAIR"]}
    for i,rows in enumerate(stream[:6400].reshape(ACTIVE,1280,1366)):
        prior = control[i]
        check(np.array_equal(rows[:,:82],prior[:,:82]) and np.array_equal(rows[:-1,82:-4],prior[:-1,82:-4])
              and np.array_equal(rows[-1,146:-4],prior[-1,146:-4]), "changed header, image, XYZ or confidence")
        pixels = packets.restore(rows,maps)
        head = wire.HEAD.unpack_from(rows[-1,50:])
        cert = wire.certificate(rows[-1,82:146],pixels,head[6],head[8])
        t = pairs[i+4][3]
        check(zlib.crc32(pixels.tobytes()) == head[9] and cert["tick"] == t
              and abs(t+cert["commit_ticks"]-b["FRAME"][i][1]) <= 4,"invalid seven-byte CRC or timestamp")
        alert.append(cert["alert_ticks"])
        commit.append(cert["commit_ticks"])
        lag.append(b["TAIL"][i][2]-t)
    def speed(key, rate):
        return rate*4/(b[key][4][1]-b[key][0][1])
    def peak_ms(values):
        return max(values)*1000/SYSTEM
    peak_wait = b["WAIT"][0][1]
    return dict(budget(d,hz), exposures=ACTIVE, fixture=sha(raw(folder/"fixture.json")),
                commit_fps=speed("FRAME",SYSTEM),tx_fps=speed("TAIL",NET),fifo=total[3],
                raw_peak=total[6],line_peak=max(total[4:6]),max_ticket=peak_wait,
                startup_cycles=(6*2*HTS+784)*SYSTEM//hz,
                min_slot=min(gaps),early=early,gaps=len(gaps),peak_100us=burst(mac,100000),
                peak_1ms=burst(mac,1000000),alert_max_ms=peak_ms(alert),
                commit_max_ms=peak_ms(commit),tx_max_ms=peak_ms(lag),
                mac_measured_packets=6400,mac_guard_packets=total[1]-6400)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("run")
    p.add_argument("--hz",type=int,choices=FREQ,nargs="+",default=list(FREQ)[1:])
    mode = p.add_mutually_exclusive_group()
    mode.add_argument("--simulate",action="store_true")
    mode.add_argument("--seal",action="store_true")
    mode.add_argument("--budget",action="store_true")
    args = p.parse_args()
    path = model.run_path(args.run)
    model.verify(path)
    if not args.simulate and not args.budget:
        packets.verify(path)
    for rate in args.hz:
        if args.simulate:
            simulate(path,rate)
        elif args.budget:
            print(budget(path,rate))
        else:
            body = json.dumps(inspect(path,rate),sort_keys=True,indent=2).encode("ascii")
            record = location(path,rate)/"capacity.json"
            if args.seal:
                create(record,body)
            check(raw(record)==body,"changed capacity receipt")
            print(sha(body),body.decode("ascii"))
