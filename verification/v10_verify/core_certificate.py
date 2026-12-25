"""Gate an II=1, grid-verified PDS profile on physical reports and replay.

Raw reports remain authoritative. No provisional seed, period averaging or
simulation substitute can satisfy the three-seed condition. No board claim.
"""
from pathlib import Path
import sys,hashlib,json,re,argparse
from timing_v10 import report,inputs,read,sha,require,BASE,OUT,ROOT
from frame_check import verify,compare

def hash_text(t):
    return hashlib.sha256(t.encode("utf-8")).hexdigest()

def implementation(directory,seed,meta,sim):
    paths=list(directory.glob(f"720p96_ii1_v7_s{seed}_*ns"))
    require(len(paths)==1,"missing project")
    folder=paths[0]
    src=directory/"src"
    script=read(folder/"impl.tcl")
    used=inputs(directory)
    require("version 2025.2 <build 211867>" in script and
            "set_arch -family Logos2 -device PG2L200H -speedgrade -6 -package FBB676" in script and
            "wait_on_tasks [get_tasks {pnr_1}] -to_action report_timing" in script,"incorrect PDS target")
    f=re.findall(r'(?m)^add_constraint "([^"]+)"',script)
    require(f==[(folder/"run.fdc").as_posix()],"constraint mix")
    v=re.findall(r'(?m)^add_design "([^"]+)" -library work -verilog$',script)
    top=folder/"v6_top_inst.v"
    require(len(v)==len(set(v))==27 and v[-1]==top.as_posix(),"file set")
    actual={}
    for t in v[:-1]:
        p=Path(t)
        name=p.relative_to(src).as_posix()
        require(p.resolve().is_relative_to(src.resolve()) and used[name]==sha(p),"unbound input")
        actual[name]=sha(p)
    expected={Path(k).name for k in read(sim/"compiled.txt").splitlines()}
    extra={"static_pair_accum_v6.v","udp_v5_framer.v","championship_v6_wrap.v"}
    require({Path(k).name for k in actual}==expected|extra and len(expected)==23,"simulation file mix")
    direction={k:re.findall(k+r"\s+\{?(\d+)\}?",script) for k in ("gplace_seed","fanout_guide")}
    require(direction==dict(gplace_seed=[str(seed)]*2,fanout_guide=[str(meta["fanout"])]*2),"actual strategy")
    fdc=read(folder/"run.fdc").strip()
    original=read(ROOT/"hardware/pds_championship/championship_v5.fdc").strip()
    period=meta["period_ps"]*.001
    new=f"-period {{{period:.3f}}} -waveform {{0.000 {period*.5:.3f}}}"
    require(original.replace("-period {10.000} -waveform {0.000 5.000}",new)==fdc and new in fdc and
            fdc.count("set_false_path")==5 and "set_multicycle_path" not in fdc,"changed timing exceptions")
    project=read(top)
    recipe=json.loads(read(src/"production_config_v7.json"))
    args={k:int(n) for k,n in re.findall(r"-G([A-Z0-9_]+)=(\d+)",read(sim/"swap1_II1_params.txt"))}
    require(args==dict(recipe,FB_MODE_II2=0),"simulation args")
    params={k:int(n) for k,n in re.findall(r"\.([A-Z0-9_]+)\((\d+)\)",project)}
    constants=("USE_V5_FB","USE_PLANE_SUB","STRICT_MASK","STRICT_C63","ENABLE_V5_CTRL")
    require(dict(params,**{k:recipe[k] for k in constants})==
            dict(args,ZNCC_FOLD_II2=0,USE_STATIC_ACCUM=1,USE_UDP_V5=1),"different generated top")
    wrapper=read(src/"pds_championship/championship_v6_wrap.v")
    require(all(f".{k}({recipe[k]})" in wrapper for k in constants),"changed wrapper")
    require(recipe["FB_MM_Q4"]==recipe["FX_INT"]*30*(1<<recipe["FRAC"]) and
            [recipe[k] for k in ("IMG_W","IMG_H","DMAX","FRAC")]==[1280,720,96,6],"profile")
    fusion=read(src/"fpga_core/sgm_5path_wta_fused.v")
    topbody=read(src/"fpga_sys/stereo_vision_top.v")
    column=read(src/"fpga_core/zncc11_refine_v6.v")
    require(re.search(r"parameter GRID_VERIFY_V9\s*=\s*1,",topbody) and "32'h5a0a959d" in topbody and
            "parameter LOCAL_CURVE_V9 = 1" in fusion and meta["grid"] and meta["curve"],"grid or curve disabled")
    require(("module sgm_vertical_v9" in fusion)==meta.get("vertical",False) and
            ("zncc_bank_v10 u_column_history(" in column)==meta.get("local_banks",False),"vertical/column selection")
    stamp=sha(folder/"impl.tcl")
    record=dict(top=sha(top),fdc=sha(folder/"run.fdc"),files=actual,
                normalized_build=used["build_normalized"],configuration=args,period_ps=meta["period_ps"],
                design=meta["design"],fanout=meta["fanout"])
    return record,stamp

def check(run,seed,sim):
    d=BASE/run
    r=report(run,seed)
    signed=OUT/f"{run}_s{seed}.json"
    require(json.dumps(r,sort_keys=True,indent=2).encode()+b"\n"==signed.read_bytes(),
            "timing receipt disagrees with regenerated evidence")
    a=compare(sim,d)
    require(a["frames"]==30 and a["cycles"]==942167 and a["crc_equal"] and a["counters_equal"],"replay")
    canon,impl=implementation(d,seed,r["strategy"],sim)
    require(set(r["checks"])=={a+" "+b for a in ("Slow","Fast") for b in ("Hold","Setup","Minimum Pulse Width")},
            "incomplete corners")
    for c in r["checks"].values():
        require(c["endpoints"]>0,"empty corner")
    return canon,dict(run=run,seed=seed,receipt=sha(signed),implementation=impl,evidence=r["evidence"],
                      passed=r["passed"],fmax=r["fmax_mhz"],util=r["util"],timing=r["checks"],
                      slow_path=r["slow_paths"][0])

def certificate(names,frames):
    require(len(names)==3 and re.fullmatch(r"A3_\d{8}_\d{6}_\d{3}",frames),"need exactly three seeds")
    directory=OUT.parent/frames
    a=verify(directory)
    require(a["core_only"] and a["all_frames_equal"] and a["frames"]==30 and a["matching_sources"]==24 and
            a["verilator"]=="b398dbb052dd72eb5aa535b6c12828ea46861074776e6a8bd1c6910e39286490",
            "wrong raw run")
    trials=[]
    records=[]
    for seed,n in enumerate(names,1):
        src,t=check(n,seed,directory)
        records.append(src)
        trials.append(t)
    require(records[0]==records[1]==records[2],"different designs or periods")
    low=min(t["fmax"] for t in trials)
    accepted=all(t["passed"] and all(c["total_slack"]==0 and c["violations"]==0 and c["slack"]>=0.
                 for c in t["timing"].values()) for t in trials)
    return dict(kind="standalone_720p96_ii1",board=False,measured_hardware_fps=None,
                checks=trials,minimum_mhz=low,all_three_closed=accepted,
                timing_inputs_sha256=hash_text(json.dumps(records[0],sort_keys=True)),
                accepted=bool(accepted and low>=105.),recipe=records[0],replay=a,
                script_sha256=sha(Path(__file__)),dependencies={k:sha(Path(__file__).with_name(k))
                       for k in ("frame_check.py","timing_v10.py")})

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("frames")
    parser.add_argument("names",nargs=3,metavar="RUN")
    opt=parser.parse_args()
    c=certificate(opt.names,opt.frames)
    name="core_"+c["timing_inputs_sha256"][:16]+".json"
    f=OUT/name
    raw=json.dumps(c,sort_keys=True,indent=2).encode()+b"\n"
    if f.exists():require(f.read_bytes()==raw,"conflicting report")
    else:
        with f.open("xb") as p:p.write(raw)
    print("three-seed",c["accepted"],"minimum MHz",c["minimum_mhz"],f,sha(f))
    if not c["accepted"]:raise SystemExit(2)
if __name__=="__main__":main()
