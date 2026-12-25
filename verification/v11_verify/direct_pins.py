"""Disconnect the Ethernet PHY in the actual DVP harness and measure raster latency.

The synthetic pin fixture observes RGB before the output DDRs. The isolated
vendor-model test covers the final pin register; no panel response is assumed.
"""
import argparse
from itertools import groupby
from pathlib import Path
import json
import subprocess
import screen_build
import swift_build
import swift_pins as fast
import cloud_pins as normal
from cloud_pins import HARN,DRIVER,EXPECTED,vectors,stimuli
from screen_build import check,read,sha,dump,lf,HERE,address,TOP


def direct_driver(body):
    def sub(old,new):
        nonlocal body
        check(body.count(old)==1,"driver changed")
        body=body.replace(old,new)
    sub(b'if(d.o_live){add(d.o_r_out);',b'''if(d.o_live){
                // Start of the image band, centres of left and right panels, final pixel.
                if(n==120*1280 || n==360*1280+320 || n==360*1280+960 || n==600*1280-1)
                    std::fprintf(stderr,"BEAM %u %u %llu\\n",scans,n,(unsigned long long)d.o_mono_time);
                add(d.o_r_out);''')
    sub(b'if(d.o_tx_en){',b'''need(!d.o_tx_en,"output with link down");
                if(d.o_tx_en){''')
    sub(b'packets>=target*1600&&video.fields>=after+2',b'!packets&&video.fields>=after+2')
    sub(b'bytes==packets*1494 && packets>=firstInvalid && packets<=firstInvalid+(damage?1599:0)',
        b'!damage && !bytes && !packets')
    return body


def home(run):
    return (swift_build if run.startswith("swift_") else screen_build).project(run)/"direct_pins"


def build(run):
    ip,mac=address()
    if run.startswith("swift_"):
        files,_=fast.inputs(run,ip,mac)
    else:
        r,_,_=screen_build.verify(run,ip,mac)
        src=screen_build.project(run)/"src"
        files={n:read(src/n) for n in r["files"] if n.endswith((".v",".vh",".hex")) and n!=TOP}
        harness=normal.wrapper(read(src/TOP))
        old,new=(v.encode() for v in screen_build.REPLACEMENTS[2])
        check(harness.count(new)==1,"video alias")
        files[HARN]=harness.replace(new,old)
        files[DRIVER]=normal.measure_wait(normal.watch(lf(read(HERE/DRIVER))))
    link=b"wire locked=1,link=1,key=1;"
    check(files[HARN].count(link)==1,"PHY signal")
    files[HARN]=files[HARN].replace(link,b"wire locked=1,link=0,key=1;")
    files[DRIVER]=direct_driver(files[DRIVER])
    meta=dict(run=run,physical=False,ethernet=False,expected=EXPECTED,
              build=sha(read(HERE/"build_direct.ps1")),tool=sha(read(Path(__file__))),
              files={k:sha(v) for k,v in files.items()})
    return files,meta


def binary(run):
    path=home(run)
    files,meta=build(run)
    check(read(path/"trial.json")==dump(meta) and
          {f.name:sha(read(f)) for f in (path/"src").iterdir()}==meta["files"],"unbound trial")
    exe=path/"obj/check.exe"
    check(sha(read(exe))==read(path/"signed.txt").decode("ascii").strip().lower(),"unbound model")
    return exe


def inspect(run,exe):
    folder=home(run)
    data=read(folder/"trace.txt")
    events={}
    for line in data.decode("ascii").splitlines():
        tag,*rest=line.split()
        check(tag in ("PAIR","FRAME","SCREEN","BEAM","TOTAL","SLOT","WAIT","POST"),"fault")
        events.setdefault(tag,[]).append(list(map(int,rest)))
    t,=events["TOTAL"]
    check(t[:3]==[5,0,0] and t[8:12]==[5,3,5,0] and t[-2:]==[0,0] and
          events["POST"]==[[0,0,0,1,0]] and len(events["FRAME"])==5,"cable dependency")
    head=[next(g) for _,g in groupby(events["SCREEN"],key=lambda r:r[1])]
    reference=[k for k,_ in groupby(vectors()["rows"][0]["display"],key=lambda r:r[1])]
    check(len(head)==len(reference)==5 and [r[1] for r in head]==reference,
          "scan corruption, repeat instead of new exposure, or missing content")
    pairs={v[0]:v[3] for v in events["PAIR"]}
    check(len(events["BEAM"])==4*len(events["SCREEN"]),"incomplete scan instrumentation")
    results=[]
    for i,(frame,screen) in enumerate(zip(events["FRAME"],head),4):
        timings=[x for x in events["BEAM"] if x[0]==screen[0]]
        check([x[1] for x in timings]==[153600,461120,461760,767999] and frame[0]==i,"scan sequence")
        delay=[x[2]-pairs[i] for x in timings]
        check(0<frame[1]-pairs[i]<delay[0]<delay[1]<delay[2]<delay[3],"negative delay")
        check(0<delay[0]-(frame[1]-pairs[i])<525000,"mailbox longer than one raster plus margin")
        results.append(dict(frame=i,scan=screen[0],crc=screen[1],vs_to_commit=frame[1]-pairs[i],
                            vs_to_rgb=delay,ms=[round(x/27000.,4) for x in delay]))
    return dict(ethernet=False,physical=False,scope="left VSYNC to internal panel RGB, 27 MHz ticks",
                transmitter_bytes=0,trace=sha(data),model=sha(read(exe)),manifest=sha(read(folder/"trial.json")),
                pairs=results)


def main():
    p=argparse.ArgumentParser()
    p.add_argument("action",choices=("stage","compiled","execute","verify"))
    p.add_argument("run")
    a=p.parse_args()
    home_dir=home(a.run)
    if a.action=="stage":
        files,meta=build(a.run)
        (home_dir/"src").mkdir(parents=True,exist_ok=False)
        for name,value in files.items():
            (home_dir/"src"/name).write_bytes(value)
        (home_dir/"trial.json").write_bytes(dump(meta))
        return
    exe=binary(a.run)
    if a.action=="compiled":return
    if a.action=="execute":
        skew,phase,fault,row=vectors()["rows"][0]["tv"]
        check(fault==row==0,"damaged stimulus")
        with (home_dir/"trace.txt").open("xb") as log:
            cp=subprocess.run([exe,str(skew),"5",str(phase),"0","0"],input=stimuli(),
                cwd=home_dir,capture_output=False,stderr=log,stdout=subprocess.PIPE,check=True,timeout=5400)
            check(not cp.stdout,"unexpected MAC data")
        out=inspect(a.run,binary(a.run))
        with (home_dir/"result.json").open("xb") as f:f.write(dump(out))
    out=inspect(a.run,exe)
    check(read(home_dir/"result.json")==dump(out),"changed proof")
    print("PASS cable down, 0 transmitted bytes, five distinct rasters")
    print("Left VSYNC to internal RGB, ms (first, left centre, right centre, last)",
          [x["ms"] for x in out["pairs"]])

if __name__=="__main__":main()
