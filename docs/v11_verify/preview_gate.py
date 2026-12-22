"""Board E96. Preserve the verified acquisition and depth chain, qualify local video."""
from optical_gate import (queue, validate, timing, need, sha, signature, get, store, RESULTS,
                          read, receiver, ip, Path, argparse, json, re)
from bus_gate import verify as bus_verify
from preview_stage import PDS, check, run_dir, payload, BLOCKS
from preview_build import check as compiled, fixed, wrapper, HARN, DRIVER
from dvp_run import WORK,frames,TV,SCENES,fixture,screen_profile
from bus_verify import COUNT,LENGTH,wire
from geometry_v10 import box_native_v10
from geometry_v11 import measure,table_native
import zlib

HERE=Path(__file__).resolve().parent
CELL=("cell_20261222_081334_763467.json","372fea4151f0e78d2c88f6f03dba96327bcf979f8053647ba7368031266e80f7")
PIX=("badge_20261222_081949_294312","50913657c354f45739d2ecd9fd3dc478d01861156ab15970c107e89ae4381dc0")
# Bench-specific numerical evidence. Nothing is downloaded from a remote source.
TRACES=(
    ["dvp_stream_20261222_084609_222087","cb026f760f2e1ef88d88ee9e9d74b154f6aa2f202b720f59089b3415aba7c5c6"],
    ["dvp_stream_20261222_084606_255830","196368682cb7bbf4c10645c7b7b1de31a275ccbf557d7b939c72a394b7aec463"],
    ["dvp_stream_20261222_084606_421431","e119cf90f1ef57be80cb449c2c9d80a29b7bf735f79e2a1dbd91c7b797a80b80"],
    ["dvp_stream_20261222_084606_884304","302de735ced5f9c17e60733d5e9faa8a3ee1058d95f135db3efe8a1dc4e10305"],
    ["dvp_stream_20261222_085126_898250","926ba5cc78895b839af3a5e4d46d28e2318823f0da2a15f11f5eb3be8c3516b3"],
)


def display(d):
    c=RESULTS/CELL[0]
    harness=WORK/PIX[0]
    r=harness/"receipt.json"
    need(fixed(c)==CELL[1] and fixed(r)==PIX[1],"missing checksummed display trials")
    cell=get(c)
    v=get(r)
    need(not cell["physical"] and cell["report"].startswith("PASS 3x307200 pixels 230400 cells 70892 stalls")
        and not v["external_monitor_verified"] and v["synthetic"] and v["binary"]==fixed(harness/"scan.exe")
        and set(v["phases"])==set("0123") and all(t["samples"]>=40837554 and
        t["published"]==9 and t["skipped"]==3 and t["luma"]==t["colour"]==8601600 for t in v["phases"].values()),
        "insufficient display coverage")
    for proof in (cell["proofs"],v["source"]):
        for k,h in proof.items():
            need(fixed(d/"src"/k if k.endswith(".v") else HERE/k)==h,"changed display "+k)
    need(set(BLOCKS)<=set(v["source"]),"display module absent")
    return dict(cell=list(CELL),raster=list(PIX),external_monitor=False)


def cores(reference,d):
    sim,exe,meta=compiled(reference)
    need(meta["top"]==fixed(d/"src/contest_board_v9.v") and
         (sim/"src"/HARN).read_bytes()==wrapper((d/"src/contest_board_v9.v").read_bytes()),"DVP wrapper")
    sets=set(meta["files"])-{HARN,DRIVER}
    need(set(BLOCKS)|{"contest_path_v9.v","camera_lines_v9.v","stereo_vision_top.v",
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
    evidence=display(d)
    need(len(TRACES)>=4,"at least two nominal and two interrupted runs required")
    v=WORK/TRACES[0][0]
    tag=get(v/"input.json")["key"]
    sim,exe,meta=cores(tag,d)
    cases=[]
    clean={}
    control=None
    for setting,(folder,digest) in enumerate(TRACES):
        need(re.fullmatch(r"dvp_stream_\d{8}_\d{6}_\d{6}",folder),"DVP name")
        root=WORK/folder
        x,y,z=(root/k for k in ("input.json","outcome.json","verified.json"))
        need(fixed(z)==digest,"DVP evidence drift")
        a,b,c=get(x),get(y),get(z)
        capture=root/"ethernet.bin"
        need(c["inputs"]==fixed(x) and c["outcome"]==fixed(y) and b["code"]==0 and
             b["output"]==fixed(capture) and b["log"]==fixed(root/"trace.txt") and
             not a["physical"] and a["synthetic"] and not c["physical"] and c["geometry"] and
             a["profile"]==p["preview_sha256"] and a["grid"]==p["payload_sha256"] and
             a["board"]==meta["run"] and a["key"]==tag and a["exe"]==fixed(exe) and
             a["version"]==fixed(sim/"manifest.json") and
             a["setting"]==setting and a["vector"]==list(TV[setting]),"DVP fixture or binary")
        for items,paths in ((c["code"],(HERE/"dvp_verify.py",HERE/"display_oracle.py",HERE/"display_predict.py",
                  Path(measure.__file__),table_native.MODULE,box_native_v10.MODULE)),
                (a["sources"],(HERE/"dvp_run.py",Path(fixture.__file__),Path(screen_profile.__file__)))):
            need({p.name:fixed(p) for p in paths}==items,"DVP test input changed")
        if control is None:control=a["sha"]
        fault=TV[setting][2]
        n=len(SCENES)-int(bool(fault))
        need(a["sha"]==control and a["count"]==len(SCENES)==5 and
             c["total"][0]==c["dec"]["complete"]==n and c["total"][8:12]==[n,3+int(bool(fault)),n,0]
             and [v["seq"] for v in c["frames"]]==[i for i in range(4,9) if i!=fault] and
             c["post"]==([1,1,12,9,2] if fault else [0,0,0,1,0]),"bad admission")
        if setting==0:
            for j in range(n):
                data=capture.read_bytes()[j*LENGTH:(j+1)*LENGTH]
                clean[4+j]=b"".join(data[i*1494+50+wire.HEADER:(i+1)*1494-4] for i in range(COUNT))
                need(len(clean[4+j])==640*480*7 and signature(clean[4+j])==c["frames"][j]["raw_sha"],
                     "invalid OSC9 data region")
        if c["prefix"]:
            k=c["prefix"]["blocks"]
            need(fault and 0<k<COUNT and c["prefix"]["crc"]==zlib.crc32(clean[fault][:k*192*7]),
                 "failed pair did not preserve the actual prefix")
        for r in c["frames"]:
            j=r["seq"]
            good=r["geometry"]
            need(signature(clean[j])==r["raw_sha"] and r["render"] in [l[1] for l in c["display"]]
                 and good["frame"]["id"]==j and bool(good.get("box"))==(j in (4,6,8)) and
                 not good["accuracy_verified"] and not good.get("error"),"mixed or missing output")
        cases.append(dict(folder=folder,record=digest,setting=setting,counts=c["total"],prefix=c["prefix"]))
    need(cases[3]["prefix"] and not cases[2]["prefix"],"expected early and mid-frame faults")
    return dict(model=tag,manifest=fixed(sim/"manifest.json"),runs=cases,tested=meta["shared"],display=evidence)


def verify(run,local):
    cfg=check(run)
    d=run_dir(run)
    need(cfg["epoch"]==96 and cfg["cell"] and cfg["allow_measurement"] is False,"not an E96 trial")
    previous=bus_verify(cfg["parent"],local)
    base=get(timing(cfg["parent"]))
    need(all(base[k]==v for k,v in previous.items()) and base["pass_internal"] and
         previous["epoch"]==95 and previous["metric"],"E95 control changed")
    p=get(d/"src/depth_profile.json")
    versions=dict(previous["ancestry"],preview=dict(manifest=fixed(d/"preview.json"),
            profile=previous["profile_json"]))
    geom=frames(d)
    grid=payload(d,p)
    src=read(d/"src/contest_mac_v9.v").lower()
    need("48'h"+receiver(local).hex()+"," in src and "160'h"+ip(local).hex()+"," in src and
         geom.wire.epoch==96 and p["wire_id"]==geom.wire.calib_id and signature(grid)==previous["grid"],
         "wrong unicast destination or geometric binding")
    return dict(run=run,mode="preview_trial",epoch=96,port=52010,private=True,
          metric=True,measurement_verified=False,profile=cfg["profile"],grid=signature(grid),
          sources=fixed(d/"preview.json"),profile_json=fixed(d/"src/depth_profile.json"),ancestry=versions,
          wire_id=p["wire_id"],sim=replay(d,p),auditor=fixed(Path(__file__)))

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
