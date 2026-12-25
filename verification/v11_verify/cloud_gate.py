"""Independent gate for the same-camera E99 build, without any hidden parent project."""
from optical_gate import queue,validate,timing,need,sha,signature,get,store,read,receiver,Path,argparse,json,re
import portable_e99 as source
from cloud_pins import certified,DVP
run_dir=source.project


def verify(run,local):
    mac=receiver(local)
    rec,geom,grid=source.verify(run,local,mac)
    d=run_dir(run)
    evidence=certified(run,local,mac)
    tests=evidence["tests"]
    need([v["index"] for v in tests]==list(DVP) and
         [v["accepted"] for v in tests]==[[4,5,6,7,8]]*2+[[4,5,7,8]]*6 and
         all(t["peak"]<=32 and len(t["supported"])==len(t["accepted"]) and
             len(t["points"])==len(t["accepted"]) and min(t["points"])>0 and max(t["supported"])>0 and max(t["alert_ticks"])<=1350000 for t in tests),
         "missing nominal or fault qualification")
    elab=read(d/"elab.log")
    need(not re.search(r"(?i)error|unknown module|dangling|expects|pruning|padding|too (many|few)",elab),
         "elaboration")
    return dict(run=run,mode="cloud_trial",epoch=99,port=52010,private=True,metric=True,
       measurement_verified=False,profile=rec["profile"][0]["profile_sha256"],grid=signature(grid),
       sources=sha(d/"assembly.json"),profile_json=signature(source.dump(rec["profile"])),
       wire_id=geom.wire.calib_id,sim=evidence,auditor=sha(Path(__file__)),elab=sha(d/"elab.log"))

def report(run,local):
    r=verify(run,local)
    d=run_dir(run)
    log=read(d/"build.log")
    need(re.findall(r"^GBE_V9_COMPLETE\s*$",log,re.M) and not re.search(r"^E:|Adm-4096",log,re.M) and
         "DONE "+run in read(d/"status.log"),"unfinished or error")
    sta=validate(d,reference=True)
    need(sta["seed"]==int(run[-1]) and len(sta["clocks"])==5 and sta["gray_dff_count"]==24,
         "clock, Gray or seed mismatch")
    bit=d/"prj_tasks/pnr_1/generate_bitstream/contest_board_v9.sbit"
    need(bit.resolve()==bit and bit.stat().st_size>10000,"missing SRAM image")
    return dict(r,sta=sta,queue=queue(d),pass_internal=sta["internal_pass"],
                external_pass=None,file=bit.as_posix(),sha=sha(bit))

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("local")
    parser.add_argument("run")
    modes=parser.add_mutually_exclusive_group(required=True)
    for k in ("pre","save","program-check"):modes.add_argument("--"+k,action="store_true")
    a=parser.parse_args()
    if a.pre:
        r=verify(a.run,a.local)
        print("PRE",r["run"],r["sim"]["source_files"],"shared files",len(r["sim"]["tests"]),"replays")
        return
    r=report(a.run,a.local)
    path=timing(a.run)
    if a.save:
        path.parent.mkdir(parents=True,exist_ok=True)
        store(path,r,True)
        print("STA",r["run"],r["sta"]["gates"],r["sta"]["resources"])
        print("WNS",{k:v["wns"] for k,v in r["sta"]["clocks"].items()})
        print("External timing not signed off",len(r["sta"]["unconstrained"]),"ports")
    need(get(path)==r and r["pass_internal"] and r["queue"]["count"]==24,"routing gate")
    if a.program_check:
        print(json.dumps(dict({k:v for k,v in r.items() if k!="sta"},receipt=sha(path))))
if __name__=="__main__":main()
