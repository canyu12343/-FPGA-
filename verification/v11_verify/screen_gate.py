"""Check the E99 display variant, including image binding and PDS package delays."""
from display_sta import validate
from optical_gate import queue,timing,need,sha,get,store,read,receiver,Path,argparse,json,re
import cloud_gate as parent
import screen_build as source
from cloud_pins import wrapper
from cloud_postroute import module
import test_screen_bridge as bridge
from audit_probe import external_delays


def verify(run,local):
    mac=receiver(local)
    rec,geom,grid=source.verify(run,local,mac)
    d=source.project(run)
    base=rec["base"]
    b=parent.run_dir(base)
    p=parent.verify(base,local)
    need(p["wire_id"]==geom.wire.calib_id and p["grid"]==source.sha(grid) and
         p["profile_json"]==source.sha(source.dump(rec["profile"])) and
         rec["parent_assembly"]==p["sources"],"unmatched sensor profile")
    # The pin harness does not include the MS7210 module or output pads.
    # Replay receipts apply only to the unchanged sensor/compute/packet path.
    ref=wrapper(source.read(b/"src"/source.TOP))
    actual=wrapper(source.read(d/"src"/source.TOP))
    before,after=(x.encode() for x in source.REPLACEMENTS[2])
    need(actual.count(after)==1 and ref==actual.replace(after,before),"sensor harness changed")
    elab=read(d/"elab.log")
    need(not re.search(r"(?i)error|unknown module|dangling|expects|pruning|padding|too (many|few)",elab),
         "elaboration")
    trial=bridge.simulate(d/"src",False)
    return dict(p,run=run,mode="screen_trial",sources=sha(d/"assembly.json"),
        auditor=sha(Path(__file__)),elab=sha(d/"elab.log"),display=trial,display_parent=base,
        inherited=dict(assembly=p["sources"],harness=source.sha(ref),scope="sensor_compute_packet_only"),
        screen_verified=False)

def check_video(d):
    base=d/"prj_tasks/pnr_1"
    data=external_delays(read(base/"report_timing/contest_board_v9.rtr"),13.468,"pix74")
    need(all(min(r["pre_edge_budget_ns"],r["post_edge_budget_ns"])>0 for r in data.values()),
         "no package sampling window")
    return data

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
