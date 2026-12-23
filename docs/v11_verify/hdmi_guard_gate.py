"""Recheck the correct 30/42 optical parent and the modified physical outputs."""
from hdmi_guard_sta import validate
from optical_gate import queue,timing,need,sha,get,store,read,receiver,Path,argparse,json,re
from cloud_pins import wrapper
from cloud_postroute import module
import guard_panel as source
import hdmi_guard_test as test
import screen_gate
import swift_gate
from screen_gate import check_video


def verify(run,local):
    mac=receiver(local)
    rec,geom,grid=source.verify(run,local,mac)
    d=source.project(run)
    base=rec["display_parent"]
    src,kind=source.parent(base)
    gate=swift_gate if kind=="guard42" else screen_gate
    p=gate.verify(base,local)
    need(p["wire_id"]==geom.wire.calib_id and p["grid"]==source.sha(grid) and
         p["profile_json"]==source.sha(source.dump(rec["profile"])) and
         rec["display_assembly"]==p["sources"],"unmatched optical parent")
    if kind=="guard42":
        need(p["rate"]==rec["rate"],"camera rate mismatch")
        swift_gate.qualify_frames(p["sim"])
    # Parent simulations stop before the MAC output and MS7210 paths.
    # Only reuse the selected sensor/compute packet harness byte for byte.
    ref=wrapper(source.read(src.project(base)/"src"/source.TOP))
    actual=wrapper(source.read(d/"src"/source.TOP))
    need(ref==actual and len(p["sim"]["tests"])==8,"sensor harness changed")
    elab=read(d/"elab.log")
    need(not re.search(r"(?i)error|unknown module|dangling|expects|pruning|padding|too (many|few)",elab),
         "elaboration")
    trial=test.simulate(d/"src")
    need(len(trial["checks"])==4 and not trial["physical"],"missing display tests")
    if source.LAYOUT in rec:
        trial["layout"]=source.evidence(d,rec)
    return dict(p,run=run,mode=kind+"_trial",sources=sha(d/"assembly.json"),
                auditor=sha(Path(__file__)),elab=sha(d/"elab.log"),display=trial,
                display_parent=base,screen_verified=False,
                inherited=dict(assembly=p["sources"],harness=source.sha(ref),
                               auditor=p["auditor"],scope="sensor_compute_packet_only"))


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

def main(kind=None):
    parser=argparse.ArgumentParser()
    parser.add_argument("local")
    parser.add_argument("run")
    modes=parser.add_mutually_exclusive_group(required=True)
    for k in ("pre","save","program-check"):modes.add_argument("--"+k,action="store_true")
    a=parser.parse_args()
    if kind is not None:need(a.run.startswith(kind+"_"),"wrong guard profile")
    if a.pre:
        r=verify(a.run,a.local)
        print("PRE",r["run"],r["sim"]["source_files"],"parent files",len(r["sim"]["tests"]),"unchanged sensor-path tests",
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
