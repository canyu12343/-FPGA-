"""Verify exact E95 flight, timing and receiving interface before volatile SRAM load."""
from optical_gate import (queue, validate, timing, need, sha, signature, get, store, RESULTS,
                          read, receiver, ip, Path, argparse, json, re)
from bus_stage import PDS, check, run_dir, payload
from bus_build import check as model
from bus_verify import frames, inputs, SCENES, LENGTH, COUNT
from test_highlight import TB
from dev_pixels import ROOT

from light_gate import LED
PIN=["bus_witness_20261222_052615_529127.json","219f58e077e083d8f7b178dff52332482203fb20b3cf5d3342b728f4b0c0b7d3"]
SIM_RUN="guard_20261222_052917_372"
TESTS=(
    ["guard_stream_20261222_053147_525661","0901313ef3edf62db72539c56e3433c94f44ccddd99bacdfc731c0ce502605ee","6e0cf002793491966fc744c2ea65888a201fb8cebc906fe1cd238b78bc44f47c"],
    ["guard_stream_20261222_053152_388467","4be7aeabc6e5b38e488b0eb5d14679455f2c4a40487e274f3c5a8a8098c5344d","246ba4c0fa29b66469f77a8a3a61d5b2397a52af7fc01dce39d15cd4b69ad1a2"]
)


def replay(d,p):
    s,exe,meta=model(SIM_RUN)
    ref=run_dir(meta["run"])
    for name in set(meta["files"])-{"tb_metric_wire_v10.v","continuous_wire_v10.cpp"}:
        a=(s/"src"/name).read_bytes()
        if name=="depth_profile.vh":
            old=(ref/"src").as_posix().encode()
            need(a.count(old)==2,"ROM paths")
            a=a.replace(old,(d/"src").as_posix().encode())
        need(a==(d/"src"/name).read_bytes(),"flight differs from board "+name)
    lamp=RESULTS/LED[0]
    need(sha(lamp)==LED[1],"exposure meter proof")
    data=get(lamp)
    need(data["run"]==get(d/"bus.json")["parent"] and data["passed"] and data["generated_only"] and data["distinct"]==64,
         "meter verification")
    for q in (d/"src/highlight_v11.v",d/"src/contest_path_v9.v",TB,TB.with_name("test_highlight.py")):
        need(sha(q)==data["implementation"][q.name],"meter or test changed")
    bus=RESULTS/PIN[0]
    need(sha(bus)==PIN[1] and bus.resolve()==bus,"SCCB proof")
    event=get(bus)
    need(event["parent"]==data["run"] and event["passed"] and event["digital_only"] and
        event["output"]==sha(d/"src/i2c_master.v") and event["feedback"].count("PASS")==3 and
        len(event["tests"])==64 and len(event["ctrl"])==2 and
        all(a>=b for a,b in zip(event["minima"],event["limits_ns"],strict=True)),"SCCB evidence")
    tb=ROOT/"verification/v10_verify/tb_camera_sccb_v10.sv"
    for name,h in event["sources"].items():
        q=(PDS/data["run"]/"src"/name if name=="i2c_master.v" else tb if name==tb.name else
           d/"src"/name if name.endswith(".v") else Path(__file__).with_name(name))
        need(sha(q)==h,"SCCB input changed "+name)
    proofs=[]
    need(len(TESTS)==2,"expected both phases")
    for i,(name,h1,h2) in enumerate(TESTS):
        root=RESULTS/name
        a,b=root/"input.json",root/"results.json"
        need(a.resolve()==a and b.resolve()==b and (sha(a),sha(b))==(h1,h2),"flight receipt changed")
        fmt,grid,_,expected,ctrl=inputs(s,exe,meta,bool(i))
        x,y=get(a),get(b)
        need(expected==x and fmt.wire.calib_id==p["wire_id"] and signature(grid)==p["payload_sha256"] and
             y["passed"] and y["synthetic"] and
             [r["name"] for r in y["frames"]]==list(SCENES) and
             all(r["score"]["pass_case"] and r["full_sha256"]==ref["full_sha256"] and
                 r["led"]==ref["led"] for r,ref in zip(y["frames"],ctrl["frames"],strict=True)) and
             (y["packets"],y["octets"],y["decoder"])==(5*COUNT,5*LENGTH,{"complete":5}),"flight failed")
        proofs.append(dict(name=name,input=h1,results=h2,line=x["line"],phase=x["phase"]))
    return dict(model=s.name,manifest=sha(s/"manifest.json"),tested=meta["shared"],runs=proofs,meter=list(LED),bus=list(PIN))

def verify(run,local):
    cfg=check(run)
    d=run_dir(run)
    need(cfg["epoch"]==95 and cfg["cell"] and cfg["allow_measurement"] is False,"not a physical scene trial")
    p=get(d/"src/depth_profile.json")
    versions={}
    home=d
    for v in ("bus","light","scene"):
        manifest=home/(v+".json")
        home=PDS/get(manifest)["parent"]
        versions[v]=dict(manifest=sha(manifest),profile=sha(home/"src/depth_profile.json"))
    frames(d)
    grid=payload(d,p)
    src=read(d/"src/contest_mac_v9.v").lower()
    need("48'h"+receiver(local).hex()+"," in src and "160'h"+ip(local).hex()+"," in src,
         "wrong unicast destination")
    return dict(run=run,mode="bus_trial",epoch=95,port=52010,private=True,
          metric=True,measurement_verified=False,profile=cfg["profile"],grid=signature(grid),
          sources=sha(d/"bus.json"),profile_json=sha(d/"src/depth_profile.json"),ancestry=versions,
          wire_id=p["wire_id"],sim=replay(d,p),auditor=sha(Path(__file__)))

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
        print("PRE",r["run"],r["sim"]["tested"],"shared files",len(r["sim"]["runs"]),"replays")
        return
    r=report(a.run,a.local)
    path=timing(a.run)
    if a.save:
        store(path,r,True)
        print("STA",r["run"],r["sta"]["gates"],r["sta"]["resources"])
        print("WNS",{k:v["wns"] for k,v in r["sta"]["clocks"].items()})
        print("External timing not signed off",len(r["sta"]["unconstrained"]),"ports")
    need(get(path)==r and r["pass_internal"] and r["queue"]["count"]==24,"routing gate")
    if a.program_check:
        print(json.dumps(dict({k:v for k,v in r.items() if k!="sta"},receipt=sha(path))))
if __name__=="__main__":main()
