"""Verify exact E94 flight, timing and receiving interface before volatile SRAM load."""
from optical_gate import (queue, validate, timing, need, sha, signature, get, store, RESULTS,
                          read, receiver, ip, Path, argparse, json, re)
from light_stage import PDS, check, run_dir, payload
from light_build import check as model
from light_verify import frames, inputs, SCENES, LENGTH, COUNT
from test_highlight import TB
from dev_pixels import ROOT

SIM_RUN="glint_20261222_031900_780"
LED=["lampcheck_20261222_032102_849941.json","a560c5313d7b27c6fb8079426b6b9e1bb42c4dcffe9aec402031a62c3a888f65"]
TESTS=(
    ["glint_stream_20261222_032133_333930","9aab23bda6e05ba15094b7c2be54be7c9716e029ff31590a1ee089f1d228c61e","e34a8156b505452ee3808c5827e6ad255daae325fa7820a18f4c7d843268717b"],
    ["glint_stream_20261222_032134_386889","fad6ebd80b2f7fe1bf20d03c86b6160157a5945f0853321eaf8dfe974d864533","d7bc584721cd9b472b9aa186e8e1ef25b1b7b61a0b263b304b0198926f7a5e0c"]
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
    need(data["run"]==meta["run"] and data["passed"] and data["generated_only"] and data["distinct"]==64,
         "meter verification")
    for q in (d/"src/highlight_v11.v",d/"src/contest_path_v9.v",TB,TB.with_name("test_highlight.py")):
        need(sha(q)==data["implementation"][q.name],"meter or test changed")
    proofs=[]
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
    return dict(model=s.name,manifest=sha(s/"manifest.json"),tested=meta["shared"],runs=proofs,meter=list(LED))

def verify(run,local):
    cfg=check(run)
    d=run_dir(run)
    need(cfg["epoch"]==94 and cfg["cell"] and cfg["allow_measurement"] is False,"not a physical scene trial")
    p=get(d/"src/depth_profile.json")
    parent=PDS/cfg["parent"]/"src/depth_profile.json"
    frames(d)
    direct=parent.parent.parent/"scene.json"
    base=PDS/get(direct)["parent"]/"src/depth_profile.json"
    grid=payload(d,p)
    src=read(d/"src/contest_mac_v9.v").lower()
    need("48'h"+receiver(local).hex()+"," in src and "160'h"+ip(local).hex()+"," in src,
         "wrong unicast destination")
    return dict(run=run,mode="light_trial",epoch=94,port=52010,private=True,
          metric=True,measurement_verified=False,profile=cfg["profile"],grid=signature(grid),
          sources=sha(d/"light.json"),profile_json=sha(d/"src/depth_profile.json"),parent_profile=sha(parent),
          parent_source=sha(direct),base_profile=sha(base),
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
