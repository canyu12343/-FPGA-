"""Compile the active-geometry part of the staged board with the independent flight bench."""
from scene_stage import check as routed, need, run_dir, get, cp, Path, re, stage, signature
from optical_gate import SIM_RUN, continuous
from dev_pixels import WORK
import sys
fixed=stage.fixed

def home(key):
    need(re.fullmatch(r"flight_[0-9]{8}_[0-9]{6}_[0-9]{3}",key),"flight id")
    d=WORK/key
    need(d.resolve()==d,"linked path")
    return d

def design(run):
    cfg=routed(run)
    d=run_dir(run)
    ctrl,exe,m=continuous.check(SIM_RUN)
    need(m["synthetic_inputs"] and m["source_profile"]==cfg["profile"],"unmatched flight profile")
    prop=get(d/"src/depth_profile.json")
    need(prop["payload_sha256"]==m["grid"] and cfg["epoch"]==93,"profile grid")
    files={}
    bench={"tb_metric_wire_v10.v","continuous_wire_v10.cpp"}
    for name,expected in get(ctrl/"manifest.json")["files"].items():
        if name in bench:
            v=(ctrl/"src"/name).read_bytes()
        else:
            name={"workcell_v10.v":"rank_v11.v","desk_strip_v10.v":"scene_gate_v11.v"}.get(name,name)
            expected=cfg["files"][name]
            v=(d/"src"/name).read_bytes()
        need(signature(v)==expected,"changed source "+name)
        files[name]=v
    need(len(files)==40 and bench.issubset(files) and
         {"rank_v11.v","scene_gate_v11.v","depth_profile.vh"}.issubset(files),"flight scope")
    return files,dict(run=run,epoch=cfg["epoch"],shared=len(files)-len(bench),
        from_board=fixed(d/"scene.json"),control=fixed(ctrl/"manifest.json"),
        recipe=fixed(Path(__file__).with_name("build_flight.ps1")),builder=fixed(Path(__file__)),
        files={k:signature(v) for k,v in files.items()})

def check(key):
    d=home(key)
    cfg=get(d/"manifest.json")
    _,expected=design(cfg["run"])
    need(expected==cfg and {p.name:fixed(p) for p in (d/"src").iterdir()}==cfg["files"],"flight inputs")
    exe=d/"obj/check.exe"
    need(fixed(exe)==(d/"signed.txt").read_text().strip().lower(),"compiled binary")
    return d,exe,cfg

if __name__=="__main__":
    _,cmd,key,*extra=sys.argv
    if cmd=="stage":
        d=home(key)
        f,m=design(*extra)
        (d/"src").mkdir(parents=True,exist_ok=False)
        for k,b in f.items():
            with (d/"src"/k).open("xb") as fd:fd.write(b)
        cp.save(d/"manifest.json",m)
    elif cmd=="verify":print(check(key)[0].name,"COMPILED")
    else:raise ValueError(cmd)
