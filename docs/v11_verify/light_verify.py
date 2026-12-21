"""Independent PCLK-to-UDP witness for the E94 profile. No real image input."""
from light_build import check,CONTROL
from light_stage import run_dir, PDS, payload, get
from dev_pixels import RESULTS
from geometry_v11 import scene, row_modes, highlight
from geometry_v10 import region_oracle
from flight_verify import (inputs as prior_inputs,check as old_check,SCENES,COUNT,LENGTH,FIRST)
from scene_gate import TESTS
from metric_wire_run_v10 import (fixture,mi,mg,parse,wire,cp,OUT,load,
    need,signature,fixed,Path,re,sys,datetime,os,subprocess,np)
import argparse


def frames(d):
    cfg=get(d/"light.json")
    parent=PDS/cfg["parent"]
    base=PDS/get(parent/"scene.json")["parent"]
    return highlight.FrameGeometry(get(d/"src/depth_profile.json"),
          get(parent/"src/depth_profile.json"),get(base/"src/depth_profile.json"))


def inputs(d,exe,meta,stress):
    board=run_dir(meta["run"])
    prop=get(board/"src/depth_profile.json")
    grid=payload(board,prop)
    fmt=frames(board)
    _,grid93,v,origin,_=prior_inputs(*old_check(CONTROL),stress)
    name,expect,expected=TESTS[int(stress)]
    a,b=RESULTS/name/"input.json",RESULTS/name/"results.json"
    need(fixed(a)==expect and fixed(b)==expected and get(a)==origin and grid93==grid,"unverified E93 witness")
    proof=dict(origin,run=d.name,board=board.name,exe=fixed(exe),source_proof=fixed(d/"manifest.json"),
          control=name,epochs=[93,94],profile=prop["meter_sha256"],
          added={q.name:fixed(q) for q in (Path(highlight.__file__),Path(__file__))})
    return fmt,grid,v,proof,get(b)

def exercise(key,stress=False):
    d,exe,meta=check(key)
    fmt,grid,v,proof,control=inputs(d,exe,meta,stress)
    phase,line,period=proof["phase"],proof["line"],proof["period"]
    logdir=RESULTS/("glint_stream_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    logdir.mkdir(exist_ok=False)
    print(logdir.name,"stress" if stress else "nominal",flush=True)
    mi.build()
    n=len(SCENES)
    decoder=mi.MetricDecoder(fmt.wire,grid,signature(grid))
    raw=[fixture.canvas(v,name) for name in SCENES]
    cp.save(logdir/"input.json",proof)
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
        single=parse(pkt,mi.MetricDecoder(fmt.wire,grid,signature(grid)))
        need(fmt.check(single)==metric and np.array_equal(single["raw_left"],raw[i][:,:,0]) and
             np.array_equal(single["raw_right"],raw[i][:,:,1]),"sensor order or parser drift")
        codes,stats,rows=highlight.candidates(fmt,last["disp_q"],last["conf"])
        oracle=region_oracle.topology(codes)
        oracle.update(stats,support_rows=rows)
        c=single["certificate"]
        need(oracle["crc"]==rank and oracle["components"]==regions and
             c["commit_ticks"]==latency and (1,2,4,6)[c["global_alert"]]==led,"CCL or LED mismatch")
        ref=control["frames"][i]
        need((ref["name"],ref["seq"],ref["tick"],ref["crc"],ref["led"],ref["full_sha256"])==
             (label,seq,stamp,metric["crc32"],led,signature(last["raw"])),"pixel drift")
        solve=fmt.inspect(single)
        score=fixture.score(label,solve)
        print("MATCH",label,seq,score["pass_case"],solve["reason"],oracle,flush=True)
        results.append(dict(name=label,seq=seq,tick=stamp,crc=metric["crc32"],score=score,held=wait,commit=latency,
            proposal=metric["proposal"],led=led,alert_ms=metric["alert_ms"],full_sha256=signature(last["raw"]),
            wire_sha256=signature(pkt),raw_high_water=raw_hi,oracle=oracle))
    need(all(x["score"]["pass_case"] for x in results),"incorrect measurement or rejection")
    need(decoder.counts["complete"]==n and not any(r for k,r in decoder.counts.items() if k!='complete'),
         "unexpected decoder events "+str(dict(decoder.counts)))
    cp.save(logdir/"results.json",dict(frames=results,packets=packets,octets=octets,
        fps=27000000./period,queue_peak=peak,slip=slip,ticket_cycles=held,
        line_fifo_high=water,decoder=dict(decoder.counts),synthetic=True,passed=True))
    print("PASS",n,"frames",packets,"packets",octets,"bytes",round(27000000./period,5),"simulated FPS")
if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("binary")
    parser.add_argument("--stress",action="store_true")
    opt=parser.parse_args()
    exercise(opt.binary,opt.stress)
