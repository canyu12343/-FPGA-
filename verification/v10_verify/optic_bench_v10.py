"""Controlled comparison with the original fixed-delay VGA scheduler.

Both modes use the same independent pinhole calibration fixture, ROM boot,
raw stereo stimulus, grid, AD-Census, SGM, refinement, postprocess and CCL.
No programming, sensor access, private stream, network or game data inputs.
"""
import os,sys,re,json,time,subprocess,hashlib,struct
from pathlib import Path
from datetime import datetime
import cadence_v10 as trace
from physical_profile_v10 import fixed,signature,np,cp,plan_rows,validate,render,ROOT,need,unpack
from test_physical_profile_v10 import example,fixture
HERE=Path(__file__).resolve().parent
PARENT="camera_20261221_190916_221493_s1"
OUT=ROOT/"board_test_kit/results_v10"
RTL=ROOT/"hardware/pds_board_vga64/contest_v10/optic_schedule_v10.v"
RUN=HERE/"build_optic_bench_v10.ps1"
HARNESS="sim_desk_core_v10.cpp"
N=640*480
def folder(k):
    need(re.fullmatch("opticbench_[0-9]{8}_[0-9]{6}_[0-9]{3}",k),"run ID")
    p=ROOT/".sim_out/v10"/k
    need(p.resolve()==p,"staging path")
    return p
def sub(s,a,b):
    need(s.count(a)==1,"source anchor "+a)
    return s.replace(a,b)
def control(src):
    vs=src["stereo_vision_top.v"].decode("utf-8-sig")
    vs=sub(vs,"    input  wire        clk,","    input wire bench_fixed,\n    input  wire        clk,")
    start=vs.index("            remap_scheduler_v6 #(")
    end=vs.index(");",start)+2
    block=vs[start:end]
    ports=[("sched_qry_v",1),("sched_qry_sof",1),("sched_qry_eol",1),("sched_qx_u",12),("sched_qy_u",12),
            ("sched_busy_u",1),("sched_can_wr_u",1),("sched_wr_win_ok",1)]
    def version(label):
        s=sub(block,"u_rsched (","u_rsched_"+label+" (")
        if label=="rows":s=sub(s,"remap_scheduler_v6 #(","optic_schedule_v10 #(")
        for signal,_ in ports:s=sub(s,"("+signal+")","("+signal+"_"+label+")")
        return s
    join="\n".join(f"            wire [{n-1}:0] {k}_fixed,{k}_rows;\n"
          f"            assign {k}=bench_fixed ? {k}_fixed : {k}_rows;" for k,n in ports)
    src["stereo_vision_top.v"]=sub(vs,block,"\n".join((join,version("fixed"),version("rows")))).encode()
    vs=src['tb_desk_core_v10.v'].decode("utf-8-sig")
    vs=sub(vs,"input clk,rst,fire","input bench_fixed,input clk,rst,fire")
    vs=sub(vs,") vision(",") vision(.bench_fixed(bench_fixed),")
    src['tb_desk_core_v10.v']=vs.encode()

def configure(d):
    src,base=trace.images(PARENT)
    v=example()[-1]
    grid,prop=fixture(v)
    # The simulation ROM is never enrolled as a physical profile.
    payload=render(d/"src",grid,prop)
    for name in ("depth_profile.vh","required_rows.hex","grid_boot.hex"):src[name]=payload[name]
    src[RTL.name]=RTL.read_bytes()
    control(src)
    s=src[HARNESS].decode('utf-8-sig')
    s=sub(s,"argc==3","argc==5")
    s=sub(s,"d.rst=1;d.clk=0;",'d.bench_fixed=std::atoi(argv[3]);d.rst=1;d.clk=0;')
    s=sub(s,"d.epoch==89","d.epoch==90")
    s=sub(s,"d.ocal==0x302cf5d8u","d.ocal==0x%08xu"%prop["wire_id"])
    s=sub(s,"int sent=0,","int peak=0;int sent=0,")
    s=sub(s,"if(d.fire)sent++;","if(d.fire)sent++;peak=std::max(peak,sent-seen);")
    s=sub(s,"(void)h;",r'''std::printf("P %d %u %u %u %u\n",peak,regions,largest,crc,hits);
            std::string fname=std::string(argv[4])+std::to_string(f)+".bin";
            std::FILE *sink=std::fopen(fname.c_str(),"wb");
            need(sink && std::fwrite(out->data(),1,5*N,sink)==5*N && !std::fclose(sink),"short test output");''')
    src[HARNESS]=("#include <string>\n"+s).encode()
    stamps={p.name:fixed(p) for p in [Path(__file__),RUN,RTL,HERE/"physical_profile_v10.py",
            HERE/"test_physical_profile_v10.py",HERE/"test_ipad_fit_v10.py",HERE/"cadence_v10.py",Path(cp.__file__)]}
    return src,dict(run=d.name,parent=PARENT,base=base,synthetic=True,physical=False,
         grid=signature(grid),params=prop["params"],budget=validate(grid,prop)[1],
         files={k:signature(b) for k,b in src.items()},code=stamps)
def stage(k):
    d=folder(k)
    (d/"src").mkdir(parents=True,exist_ok=False)
    files,data=configure(d)
    for k,b in files.items():
        with (d/"src"/k).open("xb") as f:f.write(b)
    cp.save(d/"manifest.json",data)
    print("staged",d.name,data['budget'])
def verified(d):
    f=json.loads((d/"manifest.json").read_bytes())
    need(d.name==f["run"] and f["synthetic"] is True and f["physical"] is False,"run type")
    need(f["code"][RTL.name]==fixed(RTL) and f["code"][RUN.name]==fixed(RUN)
         and f["code"][Path(__file__).name]==fixed(Path(__file__)),"controller")
    need({p.name:fixed(p) for p in (d/"src").iterdir()}==f["files"],"source change")
    exe=d/"obj/check.exe"
    need(fixed(exe)==(d/"signed.txt").read_text().strip().lower(),"executable")
    return f,exe
def execute(k,n,spacing):
    d=folder(k)
    meta,exe=verified(d)
    need(n in (1,2,4) and spacing in (1800,1829),"trial")
    environment=dict(os.environ,PATH="D:/computer/mingw64/bin;"+os.environ["PATH"])
    for mode in ("rows","fixed"):
        tag=f"{mode}_{spacing}_{n}"
        line=d/(tag+".txt")
        need(not line.exists() and not any(d.glob(tag+"_*.bin")),"output exists")
        with line.open("xb") as fd:
            print("starting",mode,spacing,n,datetime.now().isoformat(),flush=True)
            subprocess.run([str(exe),str(n),str(spacing),str(int(mode=="fixed")),tag+"_"],
              stdout=fd,stdin=subprocess.DEVNULL,cwd=d,env=environment,timeout=1800,check=True)
        print("end",datetime.now().isoformat(),flush=True)

if __name__=="__main__":
    action,k,*p=sys.argv[1:]
    if action=="stage":stage(k)
    elif action=="run":execute(k,*map(int,p))
    elif action=="verify":print(verified(folder(k))[0]["budget"])
    else:raise ValueError("test command")
