"""VGA 42.02 fps DVP stimulus, with the real E99 optical/UDP path and injected short lines."""
from swift_build import (HERE,TOP,HEADER,project,check,verify,read,lf,sha,dump,address,Path,
                         RATE,INTERVAL,LINE,TICKS)
from cloud_pins import (HARN,DRIVER,wrapper,watch,EXPECTED,vectors,stimuli,DVP,measure_wait)
import subprocess
import argparse

def target(run):
    return project(run)/"pin_trial"

def rational_clock():
    # Common clock unit 14,553,000 MHz, integer ticks for all five clocks.
    body=measure_wait(watch(lf(read(HERE/DRIVER))))
    def sub(x,y):
        nonlocal body
        check(body.count(x)==1,"stimulus drift")
        body=body.replace(x,y)
    sub(b"77000,TX=16632,PIX=28000,DVP=37125; // 2079000/27,125,74.25,56",
        b"539000,TX=116424,PIX=196000,DVP=185625; // 14553000/27,125,74.25,78.4")
    sub(b"mac=phase,video_t=phase/3+11",b"mac=7*phase,video_t=7*(phase/3+11)")
    sub(b"(start2+phase+41)",b"(start2+7*(phase+41))")
    # A delayed ticket must precede the first active HREF of the next frame.
    sub(b'run_wait<1828,"pair ticket held an entire line"',
        b'run_wait<7830,"pair ticket reached active lines"')
    sub(b'unsigned packets=0,',b'unsigned min_slot=0xffffffffu,max_slot=0,fast=0,paced=0,packets=0,')
    sub(b'prev_mac=mac_clocks;octets=0;',b'''if(packets){
                            unsigned gap=unsigned(mac_clocks-prev_mac);
                            min_slot=std::min(gap,min_slot);
                            max_slot=std::max(gap,max_slot);
                            if(gap<1744u)fast++;else paced++;
                        }
                        prev_mac=mac_clocks;octets=0;''')
    sub(b'std::fprintf(stderr,"WAIT ',b'''std::fprintf(stderr,"SLOT %u %u %u %u\\n",min_slot,max_slot,fast,paced);
    std::fprintf(stderr,"WAIT ''')
    sub(b'std::fprintf(stderr,"ERROR %u %u %u %u\\n"',b'''std::fprintf(stderr,"BUSY %u %u %u %u %u %u\\n",peak,left_peak,right_peak,raw_peak,held,d.o_skipped);
                std::fprintf(stderr,"ERROR %u %u %u %u\\n"''')
    return body

def inputs(run,ip,mac):
    d=project(run)
    r,_,_=verify(run,ip,mac)
    src=d/"src"
    files={n:read(src/n) for n in r["files"] if n.endswith((".v",".vh",".hex")) and n!=TOP}
    harness=wrapper(read(src/TOP))
    # Observe the internal raster just before the display output registers.
    bus=b"pix,prst,!key,video[26:3],video[2],video[1],video[0],"
    check(harness.count(bus)==1 and TICKS==1744,"video bus or pacing")
    files[HARN]=harness.replace(bus,b"pix,prst,!key,{r_out,g_out,b_out},de_out,hs_out,vs_out,")
    files[DRIVER]=rational_clock()
    check(len(files)==62 and files[HARN].count(b"contest_path_v9 engine(")==1,"pin path")
    meta=dict(board=sha(read(d/"assembly.json")),expected=EXPECTED,hz=float(RATE),
        verifier=sha(lf(read(Path(__file__)))),recipe=sha(lf(read(HERE/"build_swift.ps1"))),
        files={k:sha(v) for k,v in files.items()})
    return files,meta

def stage(run):
    files,meta=inputs(run,*address())
    d=target(run)
    (d/"src").mkdir(parents=True,exist_ok=False)
    for n,v in files.items():
        with (d/"src"/n).open("xb")as f:f.write(v)
    with (d/"trial.json").open("xb")as f:f.write(dump(meta))


def binary(run,ip,mac):
    d=target(run)
    files,meta=inputs(run,ip,mac)
    check(read(d/"trial.json")==dump(meta) and
          {f.name:read(f) for f in (d/"src").iterdir()}==files,"simulator source mismatch")
    pkg=d/"obj/check.exe"
    check(sha(read(pkg))==read(d/"signed.txt").decode("ascii").strip().lower(),"simulator mismatch")
    return pkg


def execute(name,index):
    ip,mac=address()
    program=binary(name,ip,mac)
    path=target(name)/str(index)
    check(not path.exists(),"new pin trial required")
    image=stimuli()
    row=vectors()["rows"][index]
    t,phase,seq,line=row["tv"]
    path.mkdir()
    with (path/"trace.txt").open("xb")as log,(path/"packets.bin").open("xb")as out:
        subprocess.run([program,str(t),"5",str(phase),str(seq),str(line)],input=image,
                     stdout=out,stderr=log,cwd=target(name),check=True,timeout=5500)
    print("PIN SIM",index,"finished")

if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("action",choices=("stage","compiled","run"))
    parser.add_argument("run")
    parser.add_argument("--index",type=int,choices=DVP)
    a=parser.parse_args()
    if a.action=="stage":stage(a.run)
    elif a.action=="compiled":print(binary(a.run,*address()).name)
    else:
        check(a.index is not None,"select a trial")
        execute(a.run,a.index)
