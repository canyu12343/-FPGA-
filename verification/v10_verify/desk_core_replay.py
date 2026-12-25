"""Pipe a local authorized slot to the verified VGA model and retain only counts.

The replay starts after DVP luma conversion. It tests the identity boot, line
scheduler, core and CCL. It does not model sensor, pin or network timing.
"""
from desk_core_build import verify,ROOT,need,sha,read,sys,json,Path
from desk_session import frames,CAMA,BOX
from datetime import datetime
import subprocess,os,re
import numpy as np


def replay(slot,sim,space):
    d,exe,cfg=verify(sim)
    need(slot in ("a","b","c") and space in (0,1829),"bad input")
    evidence=[]
    env=dict(os.environ,PATH="D:/computer/mingw64/bin;"+os.environ["PATH"])
    stamp=datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    with subprocess.Popen([exe,str(space)],stdin=subprocess.PIPE,stdout=subprocess.PIPE,
                          stderr=subprocess.PIPE,cwd=d,env=env) as p:
        try:
            # Only eight authorized inputs, all in memory. The child never
            # emits pixels. Only ten integer counters per frame are allowed.
            batch=bytearray()
            for f in frames(slot):
                q=f["disp_q"]
                evidence.append(dict(fg=int(np.count_nonzero((q>=64)&(q<=6080))),
                    error=bool(f["certificate"]["loc_error"]),usable=bool(f["certificate"]["loc_ok"])))
                batch.extend(f["raw"])
            need(len(evidence)==8 and len(batch)==8*7*640*480,"length")
            stdout,err=p.communicate(input=batch,timeout=1200)
            del batch
        except BaseException:
            p.kill()
            p.wait()
            raise
    if p.returncode:
        safe=re.findall(rb"REPLAY ERROR [a-zA-Z ]+|STATE[ 0-9]+",err)
        print("process",p.returncode,safe,"complete summaries",stdout.count(b"FRAME "))
        raise RuntimeError("replay failed")
    lines=stdout.decode("ascii").splitlines()
    need(len(lines)==9 and lines[-1]=="DRAINED","bad summary")
    for idx,(r,line) in enumerate(zip(evidence,lines)):
        need(re.fullmatch(r"FRAME( \d+){10}",line),"bad counters")
        i,n,t,stalls,fg,flags,dl,dr,dq,dc=map(int,line.split()[1:])
        need(i==idx and n==640*480 and t<1500000 and 0<=flags<16,"incomplete")
        r.update(cycles=t,stalls=stalls,rtl_fg=fg,rtl_errors=flags,
                 differences=dict(left=dl,right=dr,q6=dq,conf=dc),
                 matched=not (dl or dr or dq or dc) and r["fg"]==fg and
                         r["error"]==bool(flags) and r["usable"]==bool(not flags))
    verify(sim)
    matched=all(r["matched"] for r in evidence)
    out=BOX/("core_"+slot+"_"+str(space)+"_"+stamp+".json")
    with out.open("x",encoding="utf8") as fp:
        json.dump(dict(slot=slot,simulator=sim,design=sha(d/"design.json"),spacing=space,
            binary=sha(exe),private=True,driver=sha(Path(__file__)),
            desk_manifest=sha(CAMA/slot/"manifest.json"),frames=evidence,exact=matched),fp,indent=2)
    print(out.name,sha(out),flush=True)
    print("exact",matched,"totals",{k:sum(x["differences"][k] for x in evidence) for k in ("left","right","q6","conf")},
          "CCL bits",[r["rtl_errors"] for r in evidence],"cycles",max(r["cycles"] for r in evidence))
    need(matched,"reported stream mismatch")


if __name__=="__main__":
    need(len(sys.argv)==4,"slot simulator cadence")
    replay(sys.argv[1],sys.argv[2],int(sys.argv[3]))
