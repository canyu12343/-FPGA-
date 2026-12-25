"""Continuous flight through the same optical core. Self-contained, no I/O."""
from metric_wire_build_v10 import files,SIMROOT,fixed,signature,Path,cp,load,need,HERE,re,sys
from strip_overlay_v10 import patch

def home(k):
    need(re.fullmatch("continuous_[0-9]{8}_[0-9]{6}_[0-9]{3}",k),"run id")
    d=SIMROOT/k
    need(d.resolve()==d,"output directory")
    return d

def design(d,profile=None):
    f,record=files(d,profile,False,True)
    need(record['synthetic_inputs'] and record["source_profile"]==profile and record["epoch"]==92,
         "E92 model required")
    original=f.pop("metric_wire_v10.cpp")
    name="tb_metric_wire_v10.v"
    t=f[name]
    for src,dst in (
        (b" input clk,tx,rst,available,submit,",b" input clk,tx,rst,available,submit,\n input [31:0] queued_id,sy_line,output paired_pop,held_now,"),
        (b"line_l=1829,line_r=1829",b"line_l=sy_line,line_r=sy_line"),
        (b"lf=lseq,rf=rseq",b"lf=queued_id,rf=queued_id+31"),
        (b"    assign high_raw=raw_peak;",b"    assign paired_pop=lp && rp;\n    assign held_now=ticket_hold;\n    assign high_raw=raw_peak;"),
        (b"assign err=cancel",b"assign err=(lp!=rp) || cancel")):
        t=patch(t,src,dst)
    f[name]=t
    f["continuous_wire_v10.cpp"]=(HERE/"continuous_wire_v10.cpp").read_bytes()
    manifest=dict(base=record,files={k:signature(v) for k,v in f.items()},
       builder=fixed(Path(__file__)),recipe=fixed(HERE/"build_continuous_wire_v10.ps1"))
    return f,manifest
def stage(k,profile=None):
    d=home(k)
    (d/"src").mkdir(parents=True,exist_ok=False)
    f,manifest=design(d,profile)
    for name,data in f.items():
        with (d/"src"/name).open("xb") as fd:fd.write(data)
    cp.save(d/"manifest.json",manifest)
def check(k):
    d=home(k)
    receipt=load(d/"manifest.json")
    _,manifest=design(d,receipt["base"]["source_profile"])
    if receipt["builder"]!=manifest["builder"]:
        archive=d/"frozen"
        need(archive.resolve()==archive and receipt["base"]["source_profile"] is None,"archived version")
        manifest.update(builder=fixed(archive/"continuous_build_v10.py"),
                        recipe=fixed(archive/"build_continuous_wire_v10.ps1"))
    need(manifest==receipt and
          {f.name:fixed(f) for f in (d/"src").iterdir()}==manifest["files"],"continuous fixture changed")
    exe=d/"obj/check.exe"
    need(exe.resolve()==exe and fixed(exe)==(d/"signed.txt").read_text().strip().lower(),"binary changed")
    return d,exe,manifest["base"]
if __name__=="__main__":
    _,cmd,key,*extra=sys.argv
    if cmd=="stage":stage(key,*extra)
    elif cmd=="verify":print(check(key)[0].name,"COMPILED")
    else:raise ValueError("operation")
