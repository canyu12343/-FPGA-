"""E97 validates complete pairs before and after source-side aborts, including the last row."""
from optical_gate import (queue, validate, timing, need, sha, signature, get, store, RESULTS,
                          read, receiver, ip, Path, argparse, json, re)
from preview_gate import verify as parent_verify,display as verify_screen,TRACES as PRIMARY,BLOCKS
from resync_stage import PDS, check, run_dir, payload, CORE,GUARD,PATH
from resync_build import check as compiled, fixed, wrapper, HARN, DRIVER
from resync_run import WORK,frames,TV,SCENES,fixture,boundary
from bus_verify import COUNT,LENGTH,wire
from geometry_v10 import box_native_v10
from geometry_v11 import measure,table_native

HERE=Path(__file__).resolve().parent
TRACES=(
    ["recovery_stream_20261222_090053_154565","38dd2b0bfcdc1b20d229f40e925f77c7fe6b89b254f6893215cd52464a587f15"],
    ["recovery_stream_20261222_090440_807797","ec8f943d40bcd9e9defdf3cbee0cc8e2cd8cbbba0ece6fe10b8f1d89f4f25314"],
    ["recovery_stream_20261222_090441_859005","0639a55f59c035f45fca072ff89c9d4ffc9947e2186647f9b252a32c40e9ef0d"],
    ["recovery_stream_20261222_090052_776378","0c6c84248902a433aeea3325e934dc44a135bfb7046a055dcf983081a7a00229"],
    ["recovery_stream_20261222_090441_526036","2595289234d449b18f7af5f87be878f726db0f40c729c47938402204dfd62cf4"],
    ["recovery_stream_20261222_090052_329425","c675c6af42e3ee63a0d99a4bb0280a918562c01ce8d934e14fc5720f37da4024"],
    ["recovery_stream_20261222_090824_829327","3c3ce3b104247e1ddb5e7108529047d9f61f102b8b3a1ea66f36511796f48c68"],
    ["recovery_stream_20261222_090827_606881","7e8256314f9f94428b70815d608cdb982911b32d66edf818c0dc63daed8927ee"],
)

def cores(reference,d):
    sim,exe,meta=compiled(reference)
    need(meta["top"]==fixed(d/"src/contest_board_v9.v") and
         (sim/"src"/HARN).read_bytes()==wrapper((d/"src/contest_board_v9.v").read_bytes()),"DVP wrapper")
    sets=set(meta["files"])-{HARN,DRIVER}
    need(set(BLOCKS)|{GUARD,CORE,PATH}|{"contest_path_v9.v","camera_lines_v9.v","stereo_vision_top.v",
        "contest_queue_v10.v","depth_profile.vh","grid_boot.hex"}<=sets,"missing path")
    for name in sets:
        a=(sim/"src"/name).read_bytes()
        if name=="depth_profile.vh":
            old=(run_dir(meta["run"])/"src").as_posix().encode()
            need(a.count(old)==2,"ROM location")
            a=a.replace(old,(d/"src").as_posix().encode())
        need(a==(d/"src"/name).read_bytes(),"DVP source changed "+name)
    return sim,exe,meta


def replay(d,p):
    evidence=verify_screen(d)
    need(len(TRACES)==len(TV)==8 and len(set(name for name,h in TRACES))==8,"incomplete matrix")
    nominal=get(WORK/PRIMARY[0][0]/"verified.json")
    need(fixed(WORK/PRIMARY[0][0]/"verified.json")==PRIMARY[0][1],"control changed")
    origin=get(WORK/PRIMARY[0][0]/"input.json")
    tag=get(WORK/TRACES[0][0]/"input.json")["key"]
    sim,exe,meta=cores(tag,d)
    cases=[]
    for setting,(folder,digest) in enumerate(TRACES):
        need(re.fullmatch(r"recovery_stream_\d{8}_\d{6}_\d{6}",folder),"folder name")
        root=WORK/folder
        x,y,z=(root/k for k in ("input.json","outcome.json","verified.json"))
        need(fixed(z)==digest,"evidence drift")
        a,b,c=get(x),get(y),get(z)
        capture=root/"ethernet.bin"
        need(c["inputs"]==fixed(x) and c["outcome"]==fixed(y) and b["code"]==0 and
             b["output"]==fixed(capture) and b["log"]==fixed(root/"trace.txt") and
             not a["physical"] and a["synthetic"] and not c["physical"] and
             a["profile"]==p["resync_sha256"] and a["grid"]==p["payload_sha256"] and
             a["board"]==meta["run"] and a["key"]==tag and a["exe"]==fixed(exe) and
             a["version"]==fixed(sim/"manifest.json") and c["control"]==PRIMARY[0] and
             a["sha"]==origin["sha"] and a["count"]==len(SCENES)==5 and
             a["setting"]==c["trial"]==setting and a["vector"]==list(TV[setting]),"input or binary")
        for items,paths in ((c["versions"],(HERE/"resync_verify.py",HERE/"display_oracle.py",
                  HERE/"dvp_verify.py",Path(measure.__file__),table_native.MODULE,box_native_v10.MODULE)),
                (a["sources"],(HERE/"resync_run.py",Path(fixture.__file__),Path(boundary.__file__)))):
            need({q.name:fixed(q) for q in paths}==items,"test code drift")
        dt,phase,fault,row=TV[setting]
        n=5-int(bool(fault))
        owned=int(bool(fault) and row>0)
        total=c["total"]
        partial=total[1]-n*COUNT
        dec={"complete":n}
        if fault:dec["incomplete" if partial else "missing"]=1
        need(c["decoded"]==dec and total[0]==n and total[2]==total[1]*1494==capture.stat().st_size and
             total[8:12]==[n,3+int(bool(fault)),n,0] and total[-2:]==[int(bool(fault)),owned] and
             0<=partial<COUNT and (not partial or fault) and
             [v["seq"] for v in c["frames"]]==[i for i in range(4,9) if i!=fault] and
             c["clear"]==([[row,2 if owned else 1,owned,4*owned]] if fault else []) and
             c["post"]==([1,owned,4*owned,9,2] if fault else [0,0,0,1,0]),"bad admission or reset")
        for v in c["frames"]:
            j=v["seq"]
            r=nominal["frames"][j-4]
            sol=v["fit"]
            fid=sol["frame"]
            need(v["raw"]==r["raw_sha"] and v["render"]==r["render"] and
                 v["render"] in [m[1] for m in c["display"]] and
                 v["generation"]==int(bool(fault) and j>fault) and
                 fid["id"]==j and fid["epoch"]==97 and fid["cal"]==p["wire_id"] and
                 sol.get("box")==r["geometry"].get("box") and not sol["accuracy_verified"] and
                 not sol.get("error"),"frame, measurement or raster mismatch")
        cases.append(dict(folder=folder,record=digest,setting=setting,counts=total,prefix=partial,reset=c["clear"]))
    need(cases[5]["prefix"]>1500 and not cases[6]["prefix"] and cases[3]["prefix"]>0,"fault matrix")
    return dict(model=tag,manifest=fixed(sim/"manifest.json"),runs=cases,tested=meta["shared"],display=evidence)


def verify(run,local):
    cfg=check(run)
    d=run_dir(run)
    need(cfg["epoch"]==97 and cfg["cell"] and cfg["allow_measurement"] is False,"not E97")
    previous=parent_verify(cfg["parent"],local)
    need(previous["epoch"]==96 and previous["metric"],"control changed")
    p=get(d/"src/depth_profile.json")
    versions=dict(previous["ancestry"],resync=dict(manifest=fixed(d/"resync.json"),
            profile=previous["profile_json"]))
    geom=frames(d)
    grid=payload(d,p)
    src=read(d/"src/contest_mac_v9.v").lower()
    need("48'h"+receiver(local).hex()+"," in src and "160'h"+ip(local).hex()+"," in src and
         geom.wire.epoch==97 and p["wire_id"]==geom.wire.calib_id and signature(grid)==previous["grid"],
         "wrong unicast destination or geometry")
    return dict(run=run,mode="resync_trial",epoch=97,port=52010,private=True,
          metric=True,measurement_verified=False,profile=cfg["profile"],grid=signature(grid),
          sources=fixed(d/"resync.json"),profile_json=fixed(d/"src/depth_profile.json"),ancestry=versions,
          wire_id=p["wire_id"],sim=replay(d,p),auditor=fixed(Path(__file__)))

def report(run,local):
    r=verify(run,local)
    d=run_dir(run)
    log=read(d/"build.log")
    need(re.findall(r"^GBE_V9_COMPLETE\s*$",log,re.M) and not re.search(r"^E:|Adm-4096",log,re.M) and
         "DONE "+run in read(d/"status.log"),"unfinished or error")
    control=get(timing(check(run)["parent"]))
    need(control["epoch"]==96 and control["sources"]==r["ancestry"]["preview"]["manifest"] and
         control["profile_json"]==r["ancestry"]["resync"]["profile"] and control["grid"]==r["grid"]
         and control["sha"]==fixed(Path(control["file"])),"wrong implemented control")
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
