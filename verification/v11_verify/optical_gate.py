"""E92 lab preflight and routed evidence. Never changes camera or active profile."""
from dev_pixels import ROOT, RESULTS, OUT, store, get, dump, sha, Path, sys, re, json
sys.path.insert(0,str(ROOT/"verification/v10_verify"))
from board_stage import read, need
from board_report import validate
from direct_board import receiver, ip
from physical_profile_v10 import signature, cp
from geometry_v10.metric_scene_v10 import FrameGeometry
import optic_stage_v10 as stage
import continuous_build_v10 as continuous
import argparse

SIM_RUN="continuous_20261222_004938_290"
VECTORS={
    "continuity_20261222_005142_327507":(
        "fa018b5389856a610d1ce4feca7d4486f992336fc2fcc5886c07ee6524faeda3",
        "40c7522db3c5905459e4d381a3005513acff88a039d302fb96775cba5e03a7da"),
    "continuity_20261222_005909_337862":(
        "3001c0e69785207e8a32b2f295b3efbd365100cf3aa0bfdeb989b067d1acdc44",
        "e7aa53ca79ae6cd6dc8eb0a8690fff439fb42a21b4bbb4fd4232c3ac37d092bc")
}

def queue(d):
    # Check all six bits of both Gray crossings, including Q -> D and reset.
    f=d/"prj_tasks/syn_1/synthesize/contest_board_v9_syn.vm"
    need(f.resolve()==f,"linked file")
    body,=[x for x in re.split(r"^module ",read(f),flags=re.M) if x.startswith("contest_queue_v10")]
    found={}
    for match in re.finditer(r"^[ \t]+GTP_DFF_R\s+.*?\\([wr]s[12]\[\d+\])\s+\(([^;]+)\);",body,flags=re.M):
        cell,signals=match.groups()
        need(cell not in found,"duplicate")
        pins=re.findall(r"\.(\w+)\s*\(([^)]+)\)",signals)
        need(len(pins)==4,"connections")
        found[cell]=dict(pins)
    expected={}
    for flow,clock,reset in (("r","nt_clk","rst"),("w","tx","trst")):
        for bit in range(6):
            src=f"{flow}g[{bit}]"
            for stage in (1,2):
                target=f"{flow}s{stage}[{bit}]"
                expected[target]=dict(D=src,Q=target,CLK=clock,R=reset)
                src=target
    need(expected==found,"unexpected DFFs "+str([k for k in set(found)|set(expected) if found.get(k)!=expected.get(k)]))
    return dict(count=len(found),netlist=sha(f))

def replay(d,p):
    s,exe,meta=continuous.check(SIM_RUN)
    need(meta["synthetic_inputs"] and meta["cell"] and meta["epoch"]==p["epoch"] and
         (meta["source_profile"],meta["code"],meta["grid"])==
         (p["profile_sha256"],p["wire_id"],p["payload_sha256"]),"optical replay identity")
    tested=set(get(s/"manifest.json")["files"])-{"continuous_wire_v10.cpp","tb_metric_wire_v10.v"}
    need(len(tested)==38 and "depth_profile.vh" in tested,"shared source count")
    for k in sorted(tested):
        a=(s/"src"/k).read_bytes()
        if k=="depth_profile.vh":
            src=(s/"src").as_posix().encode()
            need(a.count(src)==2,"ROM paths")
            a=a.replace(src,(d/"src").as_posix().encode())
        need((d/"src"/k).read_bytes()==a,"board/replay mismatch "+k)
    proofs=[]
    for name,(h1,h2) in VECTORS.items():
        root=OUT/name
        a,b=root/"input.json",root/"results.json"
        need(a.resolve()==a and b.resolve()==b and (sha(a),sha(b))==(h1,h2),"simulation proof changed")
        x,y=get(a),get(b)
        need(x["run"]==s.name and x["exe"]==sha(exe) and x["synthetic"] and
             x["source_profile"]==p["profile_sha256"] and y["passed"] and y["synthetic"] and
             [r["name"] for r in y["frames"]]==["near","empty","one","cut","white"] and
             (y["packets"],y["octets"],y["decoder"])==(8000,11952000,{"complete":5}),
             "optical replay failed")
        proofs.append(dict(name=name,input=h1,results=h2,line=x["line"],phase=x["phase"]))
    return dict(model=s.name,manifest=sha(s/"manifest.json"),tested=len(tested),runs=proofs)

def payload(d,p):
    data=bytes.fromhex((d/"src/grid_boot.hex").read_text("ascii"))
    # Ten boot datagrams carry E92. The parent physical map was packed with E90.
    grid=b"".join(data[k*1034+8:min(k*1034+1032,len(data)-2)] for k in range(10))
    need(len(grid)==41*31*8 and signature(grid)==p["payload_sha256"] and
         data==b"".join(cp.grid_datagrams(grid,92)),"E92 ROM, header or CRC")
    return grid

def verify(run,local):
    cfg=stage.check(run)
    d=stage.PDS/run
    need(cfg["run_type"]=="staged_optical" and cfg["cell"] and not cfg["strip"] and
         cfg["epoch"]==92 and cfg["allow_measurement"] is False,"not staged physical E92")
    grid,parent=stage.source(cfg["profile"])
    p=get(d/"src/depth_profile.json")
    child=stage.cell_hw.rebind(parent)
    need(all(p[k]==v for k,v in child.items()) and p["mode"]=="physical" and
         p["proof"]["kind"] in ("ipad","teammate") and p["measurement_verified"] is False and
         p["wire_id"]==cfg["wire_id"] and payload(d,p)==grid,"calibration binding")
    FrameGeometry(p)
    src=read(d/"src/contest_mac_v9.v").lower()
    need("48'h"+receiver(local).hex()+"," in src and "160'h"+ip(local).hex()+"," in src,
         "wrong unicast destination")
    return dict(run=run,mode="optical_trial",epoch=92,port=52010,private=True,
          metric=True,measurement_verified=False,profile=cfg["profile"],grid=signature(grid),
          sources=sha(d/"optic.json"),profile_json=sha(d/"src/depth_profile.json"),
          wire_id=p["wire_id"],sim=replay(d,p),auditor=sha(Path(__file__)))

def timing(run):
    return RESULTS/"timing"/(run+".json")

def report(run,local):
    r=verify(run,local)
    d=stage.PDS/run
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
