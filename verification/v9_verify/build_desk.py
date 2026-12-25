"""Isolated Verilator build, VGA candidate only. Does not program a board."""
from test_center_xyz import Path,ROOT,SIM,OUT,CASES,check,save,read,digest,datetime,re,os,subprocess,argparse
from derive_desk import weighted
HERE=Path(__file__).resolve()
TOOLS=Path("D:/cerc01/oss-cad-suite")
VER=TOOLS/"bin/verilator_bin.exe"
INC=TOOLS/"share/verilator/include"
CC=Path("D:/computer/mingw64/bin/g++.exe")
CPP=HERE.with_name("sim_desk_v9.cpp")
TOP="desk_locator_v9"
FILES=[ROOT/"hardware/fpga_core"/(a+"_v9.v") for a in ("desk_locator","desk_fit","desk_vote","desk_stream","center_xyz")]


def execute(part,log,cmd):
    env=dict(os.environ)
    env["PATH"]=";".join(map(str,[CC.parent,VER.parent,TOOLS/"lib",env["PATH"]]))
    env["VERILATOR_ROOT"]=str(INC.parent)
    with (part/log).open("xb") as f:
        p=subprocess.run(list(map(str,cmd)),stdout=f,stderr=subprocess.STDOUT,cwd=part,env=env,timeout=4500)
    check(not p.returncode,(part/log).read_text(errors="replace")[-870:])


def populate(folder,votes,build):
    check(folder.parent==SIM and re.fullmatch(r"desk_build_\d{8}_\d{6}_\d{6}",folder.name),"folder")
    check(votes in (10,13,15),"unsupported vote")
    source=lambda:{p.relative_to(ROOT).as_posix():digest(p) for p in [
        *FILES,CPP,HERE,HERE.with_name("derive_desk.py"),HERE.with_name("derive_center.py"),
        HERE.with_name("test_center_xyz.py"),ROOT/"hardware/fpga_core/ccl_3d_locator.v"]}
    pins=source()
    src=folder/"src"
    obj=folder/"obj"
    if build:
        src.mkdir()
        obj.mkdir()
    data={p.name:p.read_bytes() for p in FILES+[CPP]}
    data["desk_ccl_v9.v"]=weighted(CASES["vga"]).encode()
    for k,v in data.items():
        if build:
            with (src/k).open("xb") as f:f.write(v)
        check((src/k).read_bytes()==v,"different file "+k)
    if build:
        execute(folder,"verilate.log",[VER,"--cc","--Mdir",obj,"--top-module",TOP,f"-GVOTES={votes}",
            "-Wno-WIDTH","-Wno-CASEINCOMPLETE","-Wno-UNSIGNED","-Wno-CMPCONST",
            "-Wno-UNUSED","-Wno-DECLFILENAME","-Wno-BLKSEQ","-Wno-PINMISSING",*sorted(src.glob("*.v"))])
        print(datetime.now(),"C++",flush=True)
        execute(folder,"compile.log",[CC,"-std=c++17","-O1","-Wno-attributes","-I"+str(obj),"-I"+str(INC),
            "-I"+str(INC/"vltstd"),src/CPP.name,INC/"verilated.cpp",INC/"verilated_threads.cpp",
            *sorted(obj.glob("*.cpp")),"-lpsapi","-o",folder/"run.exe"])
    check(pins==source(),"changed source")
    return dict(build=folder.name,source=pins,threshold=votes,tools={p.name:digest(p) for p in [VER,CC]},
                rtl={n:digest(src/n) for n in data},
                files={n:digest(folder/n) for n in ("verilate.log","compile.log","run.exe")})


def verify(path):
    check(path.parent==OUT and re.fullmatch(r"desk_build_\d{8}_\d{6}_\d{6}\.json",path.name),"receipt")
    a=read(path)
    folder=SIM/path.stem
    check(populate(folder,a["threshold"],False)==a,"receipt changed")
    return folder,a


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--check",type=Path)
    parser.add_argument("--votes",type=int,default=13)
    a=parser.parse_args()
    if a.check:
        f=a.check.resolve()
        verify(f)
    else:
        d=SIM/("desk_build_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
        d.mkdir()
        print(d,flush=True)
        f=OUT/(d.name+".json")
        save(f,populate(d,a.votes,True))
    print("PASS",f,digest(f))
