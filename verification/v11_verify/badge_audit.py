"""Cycle-by-cycle VGA-to-HDMI, cell quality, CCL position, and raw alert checks."""
from range_predict import Path,require,folder,get,store,sha,argparse
from dev_pixels import ROOT,WORK,stamp,re
import os,subprocess

SRC=ROOT/"hardware/pds_board_vga64/contest_v11"
RTL=SRC/"contest_view_v11.v"
BLOCKS=(RTL,SRC/"view_cell_v11.v",SRC/"view_badge_v11.v")
CPP=Path(__file__).with_name("badge_check.cpp").resolve()
PREFIX=Path("D:/cerc01/oss-cad-suite")
BIN=Path("D:/computer/mingw64/bin")


def build(series,boards):
    require(series.startswith("Range") and series.isalnum(),"engineering stimuli only")
    p=folder(series)/"group_00"
    v=get(p/"summary.json")
    require(v["inputs"]["generated_in_memory"] and not v["inputs"]["physically_captured"],"generated scenes only")
    files=[]
    proof={}
    labels=[[202,143,457,323,-1,1,465,55978],[211,139,452,329,4,2,462,55978]]
    for r,expect in zip(v["frames"][1:3],labels,strict=True):
        require([r["status"][k] for k in ("x0","y0","x1","y1","x_mm","y_mm","z_mm","status")]==expect,
                "use Range1 with the original tag settings")
        path=p/r["pixels"]
        require(path.parent==p and path.resolve()==path and path.name.startswith("synthetic_")
             and sha(path)==r["hash"] and path.stat().st_size==640*480*7,"bad wire payload")
        files.append(path)
        proof[path.name]=sha(path)
    require(len(files)==len(proof)==2,"input count")
    pins={}
    for run in boards:
        require(re.fullmatch(r"preview_\d{8}_\d{6}_\d{6}_s[123]",run),"board name")
        d=ROOT/".sim_out/pds_v10"/run/"src"
        require(all((d/f.name).resolve()==d/f.name and sha(d/f.name)==sha(f) for f in BLOCKS),
                "RTL drift")
        path=(d/"contest_path_v9.v").read_text("utf8")
        board=(d/"contest_board_v9.v").read_text("utf8")
        require(path.count("contest_view_v11 preview(clk,rst,launch,commit,cancel,v,l,q,confidence,certificate[207:32],published,skipped,")==1
                and board.count("pix,prst,!key,{r_out,g_out,b_out},de_out,hs_out,vs_out,")==1 and
                board.count("GTP_ODDR_E1 video_clock(.CLK(pix),.D0(1'b0),.D1(1'b1)")==1,"routed video link")
        pins[run]={f:sha(d/f) for f in ("contest_path_v9.v","contest_board_v9.v")}
    env=os.environ.copy()
    root=PREFIX/"share/verilator"
    inc=root/"include"
    env.update(VERILATOR_ROOT=str(root),PATH=os.pathsep.join([str(BIN),str(PREFIX/"bin"),env["PATH"]]))
    out=WORK/("badge_"+stamp())
    out.mkdir()
    print(out.name,flush=True)
    sources={ff.name:sha(ff) for ff in (*BLOCKS,CPP,Path(__file__))}
    def run(args,label):
        target=out/(label+".log")
        with target.open("xb") as log:
            rc=subprocess.run(list(map(str,args)),cwd=out,env=env,timeout=180,stdout=log,stderr=log)
        tail=target.read_text(encoding="utf8",errors="replace").strip()
        if rc.returncode:print(tail[-1180:])
        require(not rc.returncode,label)
        return tail
    run([PREFIX/"bin/verilator_bin.exe","--cc","--top-module","contest_view_v11","-Wno-WIDTH",
         "-Wno-DECLFILENAME","--Mdir",out,*BLOCKS],"verilator")
    exe=out/"scan.exe"
    run([BIN/"g++.exe","-Wno-attributes","-O2","-std=c++17","-I"+str(out),
        "-I"+str(inc),"-I"+str(inc/"vltstd"),CPP,inc/"verilated.cpp",inc/"verilated_threads.cpp",
        *sorted(out.glob("*.cpp")),"-lpsapi","-o",exe],"compile")
    results={}
    for phase in range(4):
        line=run([exe,*files,phase],"phase"+str(phase))
        print(phase,line,flush=True)
        require(line.startswith("PASS samples="),"missing coverage")
        results[str(phase)]={k:int(v) for k,v in re.findall(r"(\w+)=(\d+)",line)}
    require(sources=={ff.name:sha(ff) for ff in (*BLOCKS,CPP,Path(__file__))},"changed during run")
    print(store(out/"receipt.json",dict(source=sources,bit_source_matches=pins,stimulus=proof,synthetic=True,
              phases=results,binary=sha(exe),external_monitor_verified=False),True))


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("series")
    cli.add_argument("boards",nargs="*")
    a=cli.parse_args()
    build(a.series,a.boards)
