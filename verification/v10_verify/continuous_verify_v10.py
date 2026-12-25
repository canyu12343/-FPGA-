"""One cold boot, true back-to-back descriptors across a 32/64-bit rollover.

Synthetic sensor lines only. No image, raw frame or packet is written.
Each Ethernet frame is checked once with a fresh decoder and again through
a persistent instance. A source image or private fixture cannot be supplied.
"""
from continuous_build_v10 import check
from metric_wire_run_v10 import (fixture,verify_program,mi,mg,parse,optical,wire,inspect,cp,OUT,load,
    need,signature,fixed,Path,re,sys,datetime,os,subprocess,np)
import argparse
SCENES=("near","empty","one","cut","white")
FIRST=0xfffffffe
COUNT=1600
LENGTH=1494*COUNT

def exercise(key,ref,stress=False):
    d,exe,meta=check(key)
    grid,prop,v=optical(meta)
    need(re.fullmatch("opticwire_[0-9]{8}_[0-9]{6}_[0-9]{6}",ref),"run id")
    archive=OUT/ref
    records=load(archive/"input.json")
    need(archive.resolve()==archive and records["epoch"]==92 and records["test_only"] and
         records["synthetic"] and set(records["labels"])==set(SCENES) and
         not records["image_files"] and records["grid"]==signature(grid),"synthetic comparison")
    _,single,ctrl=verify_program(records["engine"])
    need(ctrl["source_profile"]==meta["source_profile"] and ctrl["code"]==meta["code"] and
         ctrl["overlay"]==meta["overlay"] and fixed(single)==records["exe"] and
         records["sources"][Path(fixture.__file__).name]==fixed(Path(fixture.__file__)),"wrong reference variant")
    logdir=OUT/("continuity_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    logdir.mkdir(exist_ok=False)
    phase,line,period=(23,1800,885600) if stress else (5,1829,899517)
    print(logdir.name,"stress" if stress else "nominal",flush=True)
    mi.build()
    n=len(SCENES)
    fmt=mg.FrameGeometry(prop)
    decoder=mi.MetricDecoder(fmt.wire,grid,signature(grid))
    sources={p.name:fixed(p) for p in (Path(__file__),Path(mg.__file__),Path(mi.__file__),Path(wire.__file__),
           Path(fixture.__file__),Path(__file__).with_name("metric_wire_run_v10.py"),Path(mg.workcell_v10.__file__))}
    raw=[fixture.canvas(v,name) for name in SCENES]
    cp.save(logdir/"input.json",dict(run=key,reference=ref,exe=fixed(exe),reference_proof=fixed(archive/"input.json"),
        phase=phase,line=line,period=period,first=FIRST,labels=SCENES,synthetic=True,image_files=False,
        source_profile=meta["source_profile"],
        implementation=sources,profile=prop["locator_sha256"]))
    env=dict(os.environ,PATH="D:/computer/mingw64/bin;"+os.environ["PATH"])
    print("SINGLE BOOT",datetime.now().isoformat(),flush=True)
    run=subprocess.run([exe,*map(str,(phase,FIRST,n,line,period))],input=b''.join(a.tobytes() for a in raw),
         capture_output=True,cwd=d,env=env,timeout=1500)
    text=run.stderr.decode("ascii","replace").strip()
    print(text,flush=True)
    cp.save(logdir/"events.json",dict(code=run.returncode,summary=text,wire_bytes=len(run.stdout)))
    need(run.returncode==0 and len(run.stdout)==n*LENGTH,"transaction failed")
    lines=text.splitlines()
    need(len(lines)==n+1 and lines[-1].startswith("TOTAL "),"transaction receipt")
    frames,packets,octets,peak,slip,held,water=map(int,lines[-1].split()[1:])
    need((frames,packets,octets)==(n,n*COUNT,n*LENGTH) and peak<=32 and 0<slip<=18500 and
         held>=n-1 and water<=16,"bad continuous drain")
    results=[]
    for i,label in enumerate(SCENES):
        fields=lines[i].split()
        need(fields[0]=="FRAME" and len(fields)==11,"trace")
        seq,wait,latency,used,raw_hi,led,rank,regions,lines_hi,stamp=map(int,fields[1:])
        expected=(FIRST+i)&0xffffffff
        need(seq==expected and raw_hi<=32768 and latency<=period+18500,
             "frame ID, latency or raw high water")
        pkt=run.stdout[i*LENGTH:(i+1)*LENGTH]
        last=None
        for j in range(COUNT):
            payload=pkt[1494*j+50:1494*(j+1)-4]
            last=decoder.push(payload,wire.SOURCE,100+(i*period)/27000000+j*period/27000000/COUNT)
            need((last is not None)==(j+1==COUNT),"persistent receiver failed "+str(dict(decoder.counts)))
        need(last["frame_id"]==seq and last["certificate"]["tick"]==stamp and
             decoder.validated==decoder.counts["complete"]==i+1,"ID or timestamp drift")
        if i:need((stamp-results[-1]["tick"])&0xffffffffffffffff==period,"timestamp gap")
        metric=fmt.check(last)
        trace=dict(hash=rank,regions=regions,led=led,commit=latency)
        record=inspect(pkt,trace,raw[i],grid,prop,seq)
        single_ref=load(archive/(label+".json"))
        need(metric==record["check"] and single_ref["source_digest"]==signature(raw[i].tobytes()) and
             metric["crc32"]==single_ref["check"]["crc32"] and record["oracle"]==single_ref["oracle"] and
             metric["proposal"]==single_ref["check"]["proposal"] and metric["sectors"]==single_ref["check"]["sectors"] and
             record["solve"]["box"]==single_ref["solve"]["box"],"state leaked from previous frame")
        score=fixture.score(label,record["solve"])
        need(score["pass_case"] and (metric["proposal"] is not None)==score["accepted"],"geometry gate")
        results.append(dict(name=label,seq=seq,tick=stamp,crc=metric["crc32"],score=score,held=wait,commit=latency,
            proposal=metric["proposal"],led=led,alert_ms=metric["alert_ms"],full_sha256=signature(last["raw"]),
            wire_sha256=signature(pkt),raw_high_water=raw_hi,reference=fixed(archive/(label+".json"))))
        print("MATCH",label,seq,stamp,flush=True)
    need(decoder.counts["complete"]==n and not any(r for k,r in decoder.counts.items() if k!='complete'),
         "unexpected decoder events "+str(dict(decoder.counts)))
    cp.save(logdir/"results.json",dict(frames=results,packets=packets,octets=octets,
        fps=27000000./period,queue_peak=peak,slip=slip,ticket_cycles=held,
        line_fifo_high=water,decoder=dict(decoder.counts),synthetic=True,passed=True))
    print("PASS",n,"frames",packets,"packets",octets,"bytes",round(27000000./period,5),"simulated FPS")
if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("binary")
    parser.add_argument("baseline")
    parser.add_argument("--stress",action="store_true")
    opt=parser.parse_args()
    exercise(opt.binary,opt.baseline,opt.stress)
