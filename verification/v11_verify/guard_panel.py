"""Stage a new, sealed UI variant in the normal Guard timing/programming path.

The original Guard assembler stays byte-identical, including its hash. Legacy
builds dispatch to it unchanged. Product builds regenerate the complete preview
from the accepted baseline, and hash-check the display-only test separately.
"""
from hdmi_guard_build import (read,dump,sha,lf,check,MAC,project,parent,TOP,
                              address,datetime,Path,elaborate,HERE)
import hdmi_guard_build as guard
import sys
import argparse
import json

ART=HERE.parents[1]/"hardware/pds_board_vga64"/"hdmi_ui_v16"
sys.path.insert(0,str(ART))
LAYOUT="panel_layout"
EVIDENCE="panel_raster.json"


def render(d,ip,mac,base):
    from panel_compile import build,BADGE,PREVIEW,PANEL
    files,rec,geom,grid=guard.render(d,ip,mac,base)
    before=rec["files"]
    extra,design=build(files)
    check(PANEL not in files and set(extra)=={BADGE,PREVIEW,PANEL},"unknown display unit")
    files.update(extra)
    # Unmeasured pixels use midnight blue on the new raster. Ignore that
    # background in all colour profiles, including 444 and 222. This flag
    # observes the DDR input only, not the sink and not metrology quality.
    led=guard.AUX
    before_light=b"light<=|out[26:3];"
    after_light=b"light<=|out[26:3] && out[26:3]!=(24'h06101a & mask);"
    check(files[led].count(before_light)==1,"pixel health monitor")
    files[led]=files[led].replace(before_light,after_light)
    updated={k:sha(b) for k,b in files.items()}
    check(set(updated)==set(before)|{PANEL} and
          {k for k in before if before[k]!=updated[k]}=={BADGE,PREVIEW,led},
          "non-display change")
    record=dict(design=design,source_guard=sha(dump(rec)),
                assembler=sha(lf(read(Path(__file__)))),
                generators={k:sha(lf(read(ART/k))) for k in
                    ("panel_compile.py","panel_art.py","panel_hud.v.in")})
    return files,dict(rec,files=updated,panel_layout=record),geom,grid


def verify(run,ip,mac):
    d=project(run)
    raw=read(d/"assembly.json")
    old=json.loads(raw)
    if LAYOUT not in old:return guard.verify(run,ip,mac)
    _,r,geom,grid=render(d,ip,mac,old["display_parent"])
    check(dump(r)==raw and {f.name:sha(read(f)) for f in (d/"src").iterdir()}==r["files"],
          "front panel manifest changed")
    return r,geom,grid


def evidence(d,rec):
    from panel_test import signature
    path=d/EVIDENCE
    check(path.resolve()==path and LAYOUT in rec,"unexpected raster")
    raw=read(path)
    proof=json.loads(raw)
    if proof.get("engine")=="verilator":
        from panel_proof import campaign
        check(dump(campaign(d,rec,proof["trace"]))==raw,"changed continuous raster")
        return dict(proof,receipt=sha(raw))
    sig=signature(d/"src")
    check(dump(proof)==raw and proof["assembly"]==sha(dump(rec)) and
          all(proof[k]==v for k,v in sig.items()) and proof["cycles"]==1237500 and
          proof["pixels"]==921600 and proof["synthetic"] is True and
          all(len(proof[k])==64 for k in ("reference","certificate","test_input")),
          "stale display simulation")
    return dict(proof,receipt=sha(raw))


def stage(base,seed):
    ip,mac=address()
    name=parent(base)[1]+"_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+"_s"+str(seed)
    d=project(name)
    files,r,_,_=render(d,ip,mac,base)
    (d/"src").mkdir(exist_ok=False,parents=True)
    print(name,flush=True)
    for key,b in files.items():
        with (d/"src"/key).open("xb") as f:f.write(b)
    with (d/"assembly.json").open("xb") as f:f.write(dump(r))
    elaborate(d)
    verify(name,ip,mac)
    print("STAGED",name,flush=True)


def exercise(run,ref):
    from panel_test import exercise as simulate,signature
    ip,mac=address()
    d=project(run)
    r,_,_=verify(run,ip,mac)
    check(LAYOUT in r,"no UI")
    if ref:
        previous=project(ref)
        p,_,_=verify(ref,ip,mac)
        proof=evidence(previous,p)
        check("engine" not in proof,"attach the continuous scan with panel_proof.py")
        proof.pop("receipt")
        check(all(proof[k]==v for k,v in signature(d/"src").items()),
              "cannot transfer changed raster evidence")
        proof["identical_display"]=ref
    else:
        proof=simulate(d/"src")
    check(verify(run,ip,mac)[0]==r,"source changed during simulation")
    with (d/EVIDENCE).open("xb") as f:f.write(dump(dict(proof,assembly=sha(dump(r)))))
    print("QUALIFIED",run,evidence(d,r)["receipt"],flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("run")
    g=p.add_mutually_exclusive_group()
    g.add_argument("--stage",type=int,choices=[1,2,3])
    g.add_argument("--exercise",action="store_true")
    g.add_argument("--same-display")
    a=p.parse_args()
    if a.stage:stage(a.run,a.stage)
    elif a.exercise or a.same_display:exercise(a.run,a.same_display)
    else:
        r,_,_=verify(a.run,*address())
        if LAYOUT in r:evidence(project(a.run),r)
        print("VERIFIED",a.run)
