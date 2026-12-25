"""Full raster validation of candidate-only Verilog. Never use its tile XYZ."""
from tile_replay import Path,ROOT,OUT,SIM,sha,store,stamp,get,require,Model,build,sys,source,np,configure
from geometry_v10.tile_confirmation import confirm_hints
from stereo_material import inputs
from contest_record_v9 import dump
from time import perf_counter
import json,re

def signature():
    return dict(source(),**{p.name:sha(p) for p in [Path(__file__),ROOT/"software/host_pc/geometry_v10/tile_confirmation.py",
                ROOT/"software/host_pc/geometry_v10/fast_location.py",*sorted((ROOT/"software/host_pc").glob("*.py"))]})

def raw(tag):
    if tag in ("matrix","vga"):yield from inputs(tag)
    else:
        from rtl_replay_check import check,checked_run
        from rtl_geometry_v10 import one
        d=checked_run(tag)
        check(d)
        index=get(d/"index.json")
        for pin in get(OUT/(tag+".json"))["samples"][:80]:
            x,cam=one(d,index,pin)
            key=index["rows"][pin["seq"]-1]["key"]
            yield key,pin["sha"],x,cam

def run(tag,wide,normal):
    before=signature()
    rows={}
    with Model(wide) as high,Model(normal) as low:
        for key,h,a,cam in raw(tag):
            l,r,q,c=a
            core=high if q.shape==high.shape else low
            enabled=True
            try:cfg=configure(l,q,c,cam)
            except (ValueError,np.linalg.LinAlgError) as exc:
                enabled=False
                cfg=dict(a=0,b=0,c=0,floor=0,minimum=0,margin=0,middle=0,width=0,reason=str(exc))
            result=core.frame(l,q,c,cfg,enabled=enabled)
            hint=result.get("hints",[])
            start=perf_counter()
            if result["errors"]:
                require(not result["window_count"],"error with hints")
                decision=dict(found=False,reason="invalid_frame",field_verified=False)
            else:
                decision=confirm_hints(*a,cam,cfg,hint)
            cost=1000.*(perf_counter()-start)
            require(not decision["field_verified"] and enabled==("reason" not in cfg),"invalid status")
            values=json.loads(dump(dict(plane=cfg,core=result,confirmed=decision,host_ms=cost)))
            rows[key]=dict(src=h,**values)
            if len(rows)%80==0:print(tag,len(rows),flush=True)
        designs={d.name:d.files for d in (high,low)}
    require(before==signature() and len(rows)==dict(vga=572,matrix=160).get(tag,80),"changed scene set")
    f=SIM/f"tile_rtl_{stamp()}.json"
    print(f,store(f,dict(tag=tag,sources=before,builds=designs,rows=rows,train_only=True,physical=False,
                 same_frame_replay=True)),flush=True)
    return f

if __name__=="__main__":
    for tag in sys.argv[3:]:
        f=run(tag,*sys.argv[1:3])
        from score_tile_dataset import score
        score(f)
