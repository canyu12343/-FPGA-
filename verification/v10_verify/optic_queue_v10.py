"""Calibrated-schedule stress on the paced OSC9 queue. Local traces only."""
from optic_evidence_v10 import (folder,verified,parse,OUT,cp,need,datetime,json,Path,
        fixed,subprocess,sys,os)
from collections import deque
from pace_pins_v10 import verify as pinbench
PINS="pinpace_20261221_201733_993"
PERIOD=899517
def optimistic(ticks):
    # Assume zero launch time, immediate credits and an infinitely deep FIFO.
    # All units are 1/(27*125 MHz). A lower bound above 32 is conclusive.
    close=deque()
    earliest=0
    peak=0
    reached=None
    for i,stamp in enumerate(ticks):
        t=stamp*125
        while close and close[0]<=t:close.popleft()
        peak=max(peak,len(close)+1)
        if len(close)>=32 and reached is None:reached=i
        start=max(earliest,t)
        close.append(start+1494*27)
        earliest=close[-1]+12*27
    return dict(lower_bound_slots=peak,first_impossible_index=reached)
def replay(k,spacing):
    d=folder(k)
    meta,engine=verified(d)
    pin,exe,src=pinbench(PINS)
    need(src["parent"]==meta["parent"],"queue provenance")
    label="opticqueue_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    out=(d/label)
    out.mkdir(exist_ok=False)
    result=dict(run=k,fixture_only=True,payload="diagnostic pacing test pattern",
                clock_spacing=spacing,core=fixed(engine),pins=fixed(exe),controller=fixed(Path(__file__)),
                slot_limit=32,trace={},runs=[])
    for mode in ("fixed","rows"):
        f,events=parse(d,mode,4,spacing)
        summary=dict(path=f.name,sha=fixed(f),peak=[optimistic(e['launch']) for e in events],
                next_boundary=[PERIOD-e["done"] for e in events])
        print(mode,summary,flush=True)
        result["trace"][mode]=summary
        if mode=="fixed" and (min(summary["next_boundary"])<=0 or
                  max(x["lower_bound_slots"] for x in summary["peak"])>32):continue
        need(min(summary["next_boundary"])>0,"crosses the test frame boundary")
        # Nonterminal writes are replayed at the exact last-pixel event for
        # each block. Earlier pixels in a block are issued contiguously.
        # At occupancy <31, the intra-block convention cannot cause full.
        data=[r["launch"][:-1]+[r["last_pixel"],r["done"]] for r in events]
        need(all(len(q)==1601 and min(b-a for a,b in zip(q,q[1:-1]))>=192 and
             q[-2]<q[-1] for q in data),"trace")
        t=out/(mode+".ticks")
        with t.open("x",encoding="ascii") as fd:
            for row in data:print(*row,file=fd)
            print("END",file=fd)
        for phase,bad in ((0,0),(11,0),(26,0),(5,1)):
            env=dict(os.environ,PATH="D:/computer/mingw64/bin;"+os.environ["PATH"])
            run=subprocess.run([str(exe),str(t),str(phase),str(bad)],cwd=pin,stdin=subprocess.DEVNULL,
                 env=env,capture_output=True,timeout=300)
            line=(run.stdout+run.stderr).decode("ascii",errors="replace").strip()
            print(mode,line,flush=True)
            item=dict(mode=mode,phase=phase,inject=bad,output=line,exit=run.returncode)
            if run.returncode==0:
                x=line.split()
                need(x[0]=="PASS" and int(x[1])==phase and int(x[2])==bad,"pin output")
                item.update(dict(zip(("packets","bytes","peak","before","after","steady","ref_peak","drain"),map(int,x[3:]))))
            result["runs"].append(item)
    cases=[x for x in result["runs"] if x["mode"]=="rows"]
    result["pass_rows"]=len(cases)==4 and all(x["exit"]==0 and x["peak"]<31 for x in cases)
    cp.save(OUT/(label+".json"),result)
    print(label,result["pass_rows"])
    need(result["pass_rows"],"queue regression")
if __name__=="__main__":replay(sys.argv[1],int(sys.argv[2]))
