"""Compiled E94 streaming test. The separate meter test covers exposure control."""
from light_stage import check as routed,need,run_dir,get,cp,Path,re,stage,signature
from dev_pixels import WORK
from flight_build import check as earlier
import sys
fixed=stage.fixed
CONTROL="flight_20261222_021511_174"


def home(key):
    need(re.fullmatch(r"glint_\d{8}_\d{6}_\d{3}",key),"light flight ID")
    d=WORK/key
    need(d.resolve()==d,"linked path")
    return d


def design(run):
    cfg=routed(run)
    board=run_dir(run)
    ctrl,_,proof=earlier(CONTROL)
    need(proof["run"]==cfg["parent"] and cfg["epoch"]==94,"wrong E93 control")
    bench={"tb_metric_wire_v10.v","continuous_wire_v10.cpp"}
    files={}
    changed=set()
    for k,h in proof["files"].items():
        if k in bench:raw=(ctrl/"src"/k).read_bytes()
        else:
            raw=(board/"src"/k).read_bytes()
            need(signature(raw)==cfg["files"][k],"wrong module "+k)
        if signature(raw)!=h:changed.add(k)
        files[k]=raw
    need(bench.issubset(files) and len(files)==40 and changed=={"depth_profile.vh","grid_boot.hex"},
         "unexpected stream changes "+str(changed))
    return files,dict(run=run,epoch=cfg["epoch"],shared=len(files)-len(bench),
        from_board=fixed(board/"light.json"),control=fixed(ctrl/"manifest.json"),
        recipe=fixed(Path(__file__).with_name("build_light.ps1")),builder=fixed(Path(__file__)),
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
