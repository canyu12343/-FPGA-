"""Isolated calibrated VGA core, line reader, CCL, alarms, OSC9 queue and MAC.

For the analytical test use no profile argument. A real GBE profile can be
used only after source verification. This never connects to any device.
"""
from optic_stage_v10 import previous,source,SCHEDULE,HERE,ROOT,SIMROOT
from physical_profile_v10 import (fixed,signature,cp,need,render,load,verify,BASE,Path,sys,re)
from desk_core_build import RTL
import argparse
import strip_overlay_v10 as strip_hw
import workcell_overlay_v10 as cell_hw
WRAP="""module tb_metric_wire_v10(
 input clk,tx,rst,available,submit,
 input [31:0] stim_id,input [63:0] t_now,input [7:0] stim_a,stim_b,input [9:0] row,
 output boot_ready,boot_error,retire,strobe,pub,begin_pair,err,enabled,
 output [15:0] raw_check,output [31:0] high_raw,accepted,ccl_hash,
 output [19:0] n_cc,output [7:0] byte_out,output [5:0] used,output [2:0] led);
    `include "depth_profile.vh"
    localparam W=640,H=480;
    wire [31:0] current_id,commit_id,commit_start,ok,lost;
    wire [7:0] a=stim_a,b=stim_b;
    wire booted,boot_failure,committed;
    wire [7:0] faults,octet;
    wire [3:0] join_errors;
    wire [2:0] lamps;
    wire [31:0] line_l=1829,line_r=1829;
    wire [63:0] stamp=t_now,now_tick=t_now;
    wire [31:0] lseq=stim_id,rseq=stim_id+31,pair_id=stim_id;
    wire signed [15:0] dline=0;
    wire signed [31:0] skew_ticks=-104;
    wire trst=rst,link=1,allow=1,tx_en,pair_valid=submit;
    wire lp,rp,lv=available,rv=available,le=(row==480),re=(row==480),lb=0,rb=0;
    wire [9:0] ly=row,ry=row,rd;
    wire [31:0] lf=lseq,rf=rseq;
"""
TAIL="""
    assign high_raw=raw_peak;
    assign pub=v;
    assign strobe=fire;
    assign raw_check=raw_pair;
    assign retire=commit;
    assign accepted=ok;
    assign ccl_hash=stat_crc;
    assign n_cc=regions;
    assign begin_pair=launch;
    assign boot_ready=booted;
    assign boot_error=boot_failure;
    assign err=cancel || failed || (|join_errors) || raw_failed || (|overruns) ||
               (|faults) || (|rejects) || (|lost) || (|drops);
    assign led=lamps;
    assign enabled=tx_en;
    assign byte_out=octet;
    assign used=outq.wp-outq.rp;
endmodule
"""
def folder(k):
    need(re.fullmatch("metricwire_[0-9]{8}_[0-9]{6}_[0-9]{3}",k),"run")
    d=SIMROOT/k
    need(d.resolve()==d,"output path")
    return d
def example():
    from test_physical_profile_v10 import example as sample,fixture
    v=sample()[-1]
    grid,prop=fixture(v)
    return grid,prop,v
def wrapper(txt):
    def pick(x,y):
        need(txt.count(x)==txt.count(y)==1,"wrapper anchors "+x)
        return txt[txt.index(x):txt.index(y,txt.index(x))]
    return (WRAP+pick("    wire [7:0] raw_l=","    wire [15:0] meter_l")+
        pick("    wire [3:0] objects;","    region_record_v10 #(")+
        pick("    wire [11:0] bx0","    contest_view_v10 preview(")+TAIL).encode()
def files(d,profile,strip=False,cell=False):
    need(not (strip and cell),'choose one locator')
    base,proof=previous()
    if profile:grid,prop=source(profile)
    else:grid,prop,_=example()
    need(prop["wire_id"]!=0,"profile ID")
    wanted=set(RTL)-{"ccl_3d_locator","remap_scheduler_v6"}
    wanted.update("frontier_ccl_v10 frontier_locator_v10 pair_boundary_v9 line_pair_v9 contest_stats_v9 contest_join_v9 contest_queue_v10 contest_mac_v9 contest_crc_v9".split())
    f={k+".v":base[k+".v"] for k in sorted(wanted)}
    t=f["stereo_vision_top.v"]
    need(t.count(b"remap_scheduler_v6 #(")==1,"top")
    f["stereo_vision_top.v"]=t.replace(b"remap_scheduler_v6 #(",b"optic_schedule_v10 #(")
    f[SCHEDULE.name]=SCHEDULE.read_bytes()
    vs=base["contest_path_v9.v"].decode("utf-8-sig")
    f["tb_metric_wire_v10.v"]=wrapper(vs)
    f["metric_wire_v10.cpp"]=(HERE/"metric_wire_v10.cpp").read_bytes()
    rom=render(d/"src",grid,prop)
    if cell:rom,prop=cell_hw.install(f,rom,grid,prop)
    elif strip:rom,prop=strip_hw.install(f,rom,grid,prop)
    for k in ("depth_profile.vh","grid_boot.hex","required_rows.hex"):f[k]=rom[k]
    return f,dict(name=d.name,synthetic_inputs=True,source_profile=profile,board=proof,
            epoch=prop["epoch"],strip=strip,cell=cell,overlay=prop.get("locator_sources",{}),
            grid=signature(grid),code=prop["wire_id"],params=prop["params"],
            controller=fixed(Path(__file__)),recipe=fixed(HERE/"build_metric_wire_v10.ps1"),
            sources={k:signature(b) for k,b in f.items()})
def stage(k,profile=None,strip=False,cell=False):
    d=folder(k)
    (d/"src").mkdir(parents=True,exist_ok=False)
    f,meta=files(d,profile,strip,cell)
    for key,data in f.items():
        with (d/"src"/key).open("xb") as fd:fd.write(data)
    cp.save(d/"manifest.json",meta)
    print("Synthetic sources",len(f),meta["params"],flush=True)
def verify_program(k):
    d=folder(k)
    m=load(d/"manifest.json")
    # An old build is reproducible only if the original recipe and every
    # source (including the ROM) still match the manifest bit for bit.
    _,expected=files(d,m["source_profile"],m.get("strip",False),m.get("cell",False))
    if "strip" not in m:
        for key in ("epoch","strip","overlay"):expected.pop(key)
    if "cell" not in m:
        expected.pop("cell")
        archive=d/"frozen"
        need(archive.resolve()==archive,"archive path")
        expected.update(controller=fixed(archive/Path(__file__).name),
                        recipe=fixed(archive/"build_metric_wire_v10.ps1"))
    need(m==expected,"source manifest")
    need({p.name:fixed(p) for p in (d/"src").iterdir()}==m["sources"] and
         fixed(SCHEDULE)==m["sources"][SCHEDULE.name] and fixed(HERE/"metric_wire_v10.cpp")==m["sources"]["metric_wire_v10.cpp"],
         "program source drift")
    exe=d/"obj/check.exe"
    need(exe.resolve()==exe and fixed(exe)==(d/"signed.txt").read_text().strip().lower(),"binary")
    return d,exe,m
if __name__=="__main__":
    cmd,k,*args=sys.argv[1:]
    if cmd=="stage":
        p=argparse.ArgumentParser()
        p.add_argument("--profile")
        group=p.add_mutually_exclusive_group()
        group.add_argument("--strip",action="store_true")
        group.add_argument("--cell",action="store_true")
        a=p.parse_args(args)
        stage(k,a.profile,a.strip,a.cell)
    elif cmd=="verify":print(verify_program(k)[0].name,"COMPILED")
    else:raise ValueError("operation")
