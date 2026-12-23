"""Out-of-band DVP case. Simulate VTS synchronization before row corruption.

Keep the absolute 473-cycle input motion and phase of case 4. The signed E99
servo must request a group write. Model an ACK at the next sensor VSYNC plus
its read-back delay. Do not hardwire a lock signal or change a pixel, a
deadline, or the servo RTL. This models a working SCCB contract, not the
electrical transactions or an external display.
"""
from pathlib import Path
import subprocess
import argparse
import swift_pins as pins
from swift_pins import check,read,sha,dump,project,address,HERE,DRIVER,HARN,vectors,stimuli

CASE=4
OFFSET=5


def home(run):
    return project(run)/"sync_entry"


def expand(d):
    def change(a,b):
        nonlocal d
        a=a.encode()
        check(d.count(a)==1,"driver drift "+a.decode()[:50])
        d=d.replace(a,b.encode())

    # 1. Requested after pair 1. Applied after the next right VSYNC.
    # 2. Restore 984 at the following VSYNC. 3. Two settle pairs.
    # 4. Four clean pairs required before the first release, pair nine.
    change("constexpr unsigned WARM=3;","constexpr unsigned WARM=8;")
    change("unsigned frame=0,n=0;","unsigned frame=0,n=0,extension=0;")
    change("if(++n==PERIOD)","if(++n==PERIOD+extension)")
    change("Camera left,right;",r"""Camera left,right;
    d.i_ready=1;d.i_done=0;
    unsigned commands=0,readbacks=0,apply=0;
    Time response=0;""")
    change("if(cs)d.rstn=ticks>=SYS*40;",r"""if(cs){
            d.rstn=ticks>=SYS*40;
            d.i_done=response && ticks>=response;
            if(d.i_done){
                std::fprintf(stderr,"ACK %u %u %u\n",right.frame+1,++readbacks,unsigned(d.o_corrections));
                response=0;
            }
            d.i_ready=(!response && !apply && !d.i_done);
        }
        if(cr && ticks>=start2 && !right.n && apply){
            need(!response && right.frame+1==commands+1,"VTS applied on wrong frame");
            right.extension=(apply-984)*(LINE/2);
            std::fprintf(stderr,"APPLY %u %u %u\n",right.frame+1,apply,right.extension);
            apply=0;
            response=ticks+Time(42000)*SYS; // read-back response after the frame edge
        }""")
    change("if(d.err!=(abort_count?2:0)",r"""unsigned expected_command=0;
            if(d.o_cmd){
                need(d.i_ready && d.o_eye && !response && !apply && commands<2 &&
                     d.o_value==(commands?984:985) && right.frame==commands,
                     "invalid servo transaction");
                apply=d.o_value; ++commands;
                expected_command=8192;
                std::fprintf(stderr,"VTS %u %u %u\n",d.o_pair_id,unsigned(d.o_eye),unsigned(d.o_value));
            }
            if(d.err!=(expected_command+(abort_count?2:0))""")
    change('d.final();return 0;',r"""need(commands==2 && readbacks==2 && !apply && !response && d.o_corrections==1 &&
             d.o_vts_locked && !right.extension,"missing VTS restore or lock");
    d.final();return 0;""")
    return d


def inputs(run,ip,mac):
    files,prior=pins.inputs(run,ip,mac)
    body=files[HARN]
    pairs=[
        (b"input clk,tx,pix,",b"input i_ready,i_done,output o_cmd,o_eye,output [15:0] o_value,o_corrections, input clk,tx,pix,"),
        (b"wire vts_ready=1,vts_done=0,vts_failed=0;",b"wire vts_ready=i_ready,vts_done=i_done,vts_failed=0;"),
        (b"assign o_vts_locked=vts_locked;",b"""assign o_vts_locked=vts_locked;
    assign o_cmd=vts_req;
    assign o_eye=vts_eye;
    assign o_value=vts_value;
    assign o_corrections=vts_app;""")]
    for original,delta in pairs:
        check(body.count(original)==1,"VTS boundary")
        body=body.replace(original,delta)
    files[HARN]=body
    files[DRIVER]=expand(files[DRIVER])
    recipe=dict(verifier=sha(read(Path(__file__))),recipe=sha(read(HERE/"build_acquire.ps1")),
                files={k:sha(v) for k,v in files.items()},parent=sha(dump(prior)),
                offset=OFFSET,case=CASE,physical=False)
    return files,recipe


def binary(run,ip,mac):
    d=home(run)
    files,recipe=inputs(run,ip,mac)
    check(read(d/"trial.json")==dump(recipe) and
          {f.name:read(f) for f in (d/"src").iterdir()}==files,"acquisition manifest")
    exe=d/"obj/check.exe"
    check(sha(read(exe))==read(d/"signed.txt").decode("ascii").strip().lower(),"acquisition executable")
    return exe


def run(mode,name):
    path=home(name)
    if mode=="stage":
        files,rec=inputs(name,*address())
        (path/"src").mkdir(exist_ok=False,parents=True)
        for file,body in files.items():
            with (path/"src"/file).open("xb") as f:f.write(body)
        with (path/"trial.json").open("xb") as f:f.write(dump(rec))
        return
    exe=binary(name,*address())
    if mode=="compiled":
        print("VALIDATED",exe.name)
        return
    t,phase,seq,line=vectors()["rows"][CASE]["tv"]
    check((t,phase,seq,line)==(-473,12491,6,430),"changed out-of-range test")
    with (path/"trace.txt").open("xb") as log,(path/"packets.bin").open("xb") as out:
        subprocess.run([exe,str(t),"5",str(phase),str(seq+OFFSET),str(line)],input=stimuli(),
                       stdout=out,stderr=log,cwd=path,check=True,timeout=6000)
    print("PASS servo transaction, VTS update, restore, cancellation and full stream")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("action",choices=("stage","compiled","run"))
    p.add_argument("run")
    a=p.parse_args()
    run(a.action,a.run)
