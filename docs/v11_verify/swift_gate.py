"""Qualify the high-rate E99 build without inheriting a 30-Hz test receipt."""
from display_sta import validate
from optical_gate import queue,timing,need,sha,get,store,read,receiver,Path,argparse,json,re
import swift_build as source
from swift_audit import certified,DVP
from cloud_postroute import module
from screen_gate import check_video
import test_screen_bridge as bridge


def qualify_frames(evidence):
    cases=evidence["tests"]
    expected=[[4,5,6,7,8]]*2+[[4,5,7,8]]*6
    expected[4]=[9,10,12,13]
    need([t["index"] for t in cases]==list(DVP) and
         [t["accepted"] for t in cases]==expected,
         "nominal and short-line recovery cases required")
    for t in cases:
        n=len(t["accepted"])
        if t["index"]==4:
            sync=t["servo"]
            need(sync and sync["modeled_sccb"] and sync["first"]==9 and sync["offset"]==5 and
                 sync["pre"]==473 and abs(sync["post"]+180)<=1 and
                 sync["apply"]==[[2,985,1896],[3,984,0]],"relock not demonstrated")
        else:need(t["servo"] is None,"unexpected sensor correction")
        need(0<t["peak"]<32 and t["longest"]<7830 and t["slots"][0]>=1506 and
             len(t["points"])==len(t["supported"])==len(t["alert_ticks"])==n and
             min(t["points"])>0 and max(t["supported"])>0 and 0<min(t["alert_ticks"]) and
             max(t["alert_ticks"])<=1350000 and len(t["scan_crcs"])==n and
             len(t["paired"])==(12 if t["index"]==4 else 7) and all(abs(v-source.INTERVAL)<1 for v in t["paired"]) and
             len(t["commit_cycles"])==n and
             all(0<v<=source.INTERVAL+7830 for v in t["commit_cycles"]),
             "FIFO, point, latency, display or cadence evidence missing")


def verify(run,local):
    mac=receiver(local)
    rec,geom,grid=source.verify(run,local,mac)
    d=source.project(run)
    evidence=certified(run,local,mac)
    qualify_frames(evidence)
    need(rec["rate"]["dvp_hz"]==source.PCLK and rec["rate"]["clock_per_pair"]==source.PERIOD
         and 42<float(source.RATE)<42.1 and rec["mode"]=="vga42_screen","camera rate")
    elab=read(d/"elab.log")
    need(not re.search(r"(?i)error|unknown module|dangling|expects|pruning|padding|too (many|few)",elab),
         "elaboration")
    trial=bridge.simulate(d/"src",False)
    return dict(run=run,mode="swift_trial",epoch=99,port=52010,private=True,metric=True,
        measurement_verified=False,profile=rec["profile"][0]["profile_sha256"],grid=source.sha(grid),
        profile_json=source.sha(source.dump(rec["profile"])),wire_id=geom.wire.calib_id,
        rate=rec["rate"],sim=evidence,sources=sha(d/"assembly.json"),auditor=sha(Path(__file__)),
        elab=sha(d/"elab.log"),display=trial,screen_verified=False)


def report(run,local):
    r=verify(run,local)
    d=source.project(run)
    log=read(d/"build.log")
    need(re.findall(r"^GBE_V9_COMPLETE\s*$",log,re.M) and not re.search(r"^E:|Adm-4096",log,re.M) and
         "DONE "+run in read(d/"status.log"),"unfinished or error")
    sta=validate(d)
    need(sta["seed"]==int(run[-1]) and len(sta["clocks"])==5 and sta["gray_dff_count"]==24,
         "clock, Gray or seed mismatch")
    bit=d/"prj_tasks/pnr_1/generate_bitstream/contest_board_v9.sbit"
    need(bit.resolve()==bit and bit.stat().st_size>10000,"missing SRAM image")
    xyz=module(d/"prj_tasks/pnr_1/place_route/contest_board_v9.ror")
    return dict(r,sta=sta,queue=queue(d),pass_internal=sta["internal_pass"],placed_xyz=xyz,
                video_delays=check_video(d),external_pass=None,file=bit.as_posix(),sha=sha(bit))

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("local")
    parser.add_argument("run")
    modes=parser.add_mutually_exclusive_group(required=True)
    for k in ("pre","save","program-check"):modes.add_argument("--"+k,action="store_true")
    a=parser.parse_args()
    if a.pre:
        r=verify(a.run,a.local)
        print("PRE",r["run"],r["sim"]["source_files"],"source files",len(r["sim"]["tests"]),"high-rate sensor-path tests",
              len(r["display"]["checks"]),"new bridge tests")
        return
    r=report(a.run,a.local)
    path=timing(a.run)
    if a.save:
        path.parent.mkdir(parents=True,exist_ok=True)
        store(path,r,True)
        print("STA",r["run"],r["sta"]["gates"],r["sta"]["resources"])
        print("WNS",{k:v["wns"] for k,v in r["sta"]["clocks"].items()})
        print("Display package delay envelope",r["video_delays"])
        print("External timing not signed off",len(r["sta"]["unconstrained"]),"ports")
    need(get(path)==r and r["pass_internal"] and r["queue"]["count"]==24,"routing gate")
    if a.program_check:
        print(json.dumps(dict({k:v for k,v in r.items() if k!="sta"},receipt=sha(path))))
if __name__=="__main__":main()
