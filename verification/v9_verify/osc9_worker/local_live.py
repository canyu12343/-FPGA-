"""Windows serial Verilator runner for the identical functional vectors. Never transmits or flashes."""
import argparse,hashlib,io,json,os,re,sys,zipfile,subprocess
from datetime import datetime
from pathlib import Path
from cloud_live import verify_warp,audit,TOP,CASES,WARP
from live_fixtures import vector,stimulus,harness,ports
from live_exchange import pack,ROOT,SIM,sha,hashb,check
from report_io import directory

HERE=Path(__file__).resolve()
TOOLS=Path("D:/cerc01/oss-cad-suite")
CC=Path("D:/computer/mingw64/bin/g++.exe")
VER=TOOLS/"bin/verilator_bin.exe"
INC=TOOLS/"share/verilator/include"
ART=ROOT/"verification/board_test_kit/results_v9"


def write(path,s):
    with path.open("xb") as f:f.write(s if isinstance(s,bytes) else s.encode("utf8"))


def stage():
    path,blob,fp=pack()
    check(path.read_bytes()==blob,"pack mismatch")
    d=SIM/("live_sim_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3])
    (d/"src").mkdir(parents=True)
    print(d.name,flush=True)
    with zipfile.ZipFile(io.BytesIO(blob)) as z:
        for k in z.namelist():
            check(Path(k).name==k and re.fullmatch(r"\w+\.\w+",k),"unexpected archive name")
            write(d/"src"/k,z.read(k))
    write(d/"src"/HERE.name,HERE.read_bytes())
    sources=d/"src"
    for label,warp in (("identity",False),("synthetic",True)):
        q=d/label
        q.mkdir()
        h,txt=vector(warp)
        write(q/"depth_profile.vh",h)
        write(q/"grid_boot.hex",txt)
        write(q/"input.bin",stimulus(warp))
        write(q/(TOP+".sv"),ports((sources/(TOP+".sv")).read_text()))
        write(q/"main.cpp",harness((sources/"sim_contest_stream_v9.cpp").read_text(),warp))
    hashes={p.relative_to(d).as_posix():sha(p) for p in d.rglob("*") if p.is_file()}
    write(d/"hashes.json",json.dumps(dict(job=fp,inputs=hashes),indent=2))
    seal(d)
    print("READY serial offline run",d,flush=True)
    return d


def seal(d):
    m=json.loads((d/"hashes.json").read_bytes())
    z,b,f=pack()
    check(m["job"]==f==sha(d/"src/job.json") and z.read_bytes()==b,"identity")
    with zipfile.ZipFile(io.BytesIO(b)) as a:
        for k in a.namelist():check((d/"src"/k).read_bytes()==a.read(k),k)
    check((d/"src"/HERE.name).read_bytes()==HERE.read_bytes(),"runner")
    for k,h in m["inputs"].items():check(sha(d/k)==h,k)
    check(len(list((d/"src").glob("*.v")))==43 and len(m["inputs"])==61,"snapshot")
    for label,warp in (("identity",False),("synthetic",True)):
        q=d/label
        h,txt=vector(warp)
        check((q/"depth_profile.vh").read_text()==h and (q/"grid_boot.hex").read_text()==txt,"test profile")
        check((q/(TOP+".sv")).read_text()==ports((d/"src"/(TOP+".sv")).read_text()),"tb")
        check((q/"main.cpp").read_text()==harness((d/"src"/"sim_contest_stream_v9.cpp").read_text(),warp),"stimulus code")
    return f


def compile_one(d,label):
    q=d/label
    obj=q/"obj"
    obj.mkdir()
    env=dict(os.environ)
    env["PATH"]=";".join([str(CC.parent),str(VER.parent),str(TOOLS/"lib"),env["PATH"]])
    env["VERILATOR_ROOT"]=str(INC.parent)
    def run(log,cmd):
        with (q/log).open("xb") as f:
            p=subprocess.run([str(s) for s in cmd],stdout=f,stderr=subprocess.STDOUT,cwd=q,env=env)
        if p.returncode:
            print((q/log).read_text(errors="replace")[-1800:])
            raise RuntimeError(log)
    flags="WIDTH CASEINCOMPLETE UNSIGNED CMPCONST UNUSED UNOPTFLAT DECLFILENAME BLKSEQ PINMISSING MULTIDRIVEN LATCH"
    run("verilate.log",[VER,"--cc","--Mdir",obj,"--top-module",TOP,"-I"+str(q),
         *["-Wno-"+w for w in flags.split()],q/(TOP+".sv"),*sorted((d/"src").glob("*.v"))])
    run("compile.log",[CC,"-std=c++17","-O2","-Wno-attributes","-I"+str(obj),"-I"+str(INC),"-I"+str(INC/"vltstd"),
             q/"main.cpp",INC/"verilated.cpp",INC/"verilated_threads.cpp",*sorted(obj.glob("*.cpp")),"-lpsapi","-o",q/"run.exe"])
    print("Built",label,flush=True)


def batch(d,label,warp,verify):
    q=d/label
    if not verify:compile_one(d,label)
    check((q/"input.bin").read_bytes()==stimulus(warp),"unexpected image")
    result=dict(runner=sha(q/"run.exe"),pattern=sha(q/"input.bin"),cases={})
    for tag,n,skew,mode in (WARP if warp else CASES):
        sub=q/tag
        if not verify:
            sub.mkdir()
            write(sub/"grid_boot.hex",(q/"grid_boot.hex").read_bytes())
            with (sub/"run.log").open("xb") as g:
                proc=subprocess.run([str(q/"run.exe"),str(n),str(skew),str(mode),"0",str(q/"input.bin")],cwd=sub,
                                    stdout=g,stderr=subprocess.STDOUT)
            write(sub/"exit.txt",str(proc.returncode)+"\n")
        check(sha(sub/"grid_boot.hex")==sha(q/"grid_boot.hex"),"ROM")
        log=(sub/"run.log").read_text(errors="replace")
        row=dict(log_hash=sha(sub/"run.log"),exit=int((sub/"exit.txt").read_text()))
        try:
            check(not row["exit"],"monitor")
            row.update(verify_warp(sub,n,skew,log) if warp else audit(sub,n,skew,mode,log))
            fields={k:int(v) for k,v in re.findall(r"([a-z_]+)=(-?\d+)",log)}
            if mode==5:check(fields["deferred"]>=n-1 and 0<fields["wait_peak"]<18500,"pending")
            row.update(fields=fields,wire_hash=sha(sub/"frames.wire"))
        except Exception as exc:
            row["failure"]=str(exc) or type(exc).__name__
            print(log[-650:])
        result["cases"][tag]=row
        print(tag,row.get("failure","PASS"),flush=True)
    return result


def full(d,verify):
    evidence=dict(system="Windows",project=d.name,job=seal(d),raw=sha(d/"hashes.json"),simulated_only=True,
                  runner_sha256=sha(HERE),tests={})
    for label,warp in (("identity",False),("synthetic",True)):
        evidence["tests"][label]=batch(d,label,warp,verify)
    seal(d)
    passed=all(not row.get("failure") for t in evidence["tests"].values() for row in t["cases"].values())
    if passed:
        try:compare(evidence)
        except Exception as exc:
            evidence["equivalence_failure"]=str(exc)
            passed=False
    evidence["passed"]=passed
    path=ART/(d.name+".json")
    if verify:check(json.loads(path.read_bytes())==evidence,"changed result")
    else:write(path,json.dumps(evidence,indent=2))
    if not passed:raise SystemExit(1)
    print("PASS Windows OSC9 integration",path)


def compare(e):
    orig=ROOT/"verification/board_test_kit/results_v9/dot/return/osc9_1a104b930c0a.json"
    check(sha(orig)=="093da0246d0a3a0c20b0869f5d3e123ee7b6a27df7704a5865955eb1f9996912","original receipt")
    old=json.loads(orig.read_bytes())["cases"]["valid"]["frames"]
    for group in ("identity","synthetic"):
        cases=e["tests"][group]["cases"]
        for name,r in cases.items():
            if name=="skew":check(r["blocked"],"skew");continue
            for k,v in r["frames"].items():
                primary=old[str((int(k)-1)%3+1)]["payload"]
                if group=="identity":check(primary==v["payload"],name+" pixel change")
                else:check(primary!=v["payload"]==cases["remap"]["frames"][k]["payload"],"remap changed")


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    op=cli.add_mutually_exclusive_group(required=True)
    op.add_argument("--stage",action="store_true")
    op.add_argument("--run")
    op.add_argument("--check")
    a=cli.parse_args()
    if a.stage:stage()
    else:full(directory(a.run or a.check,"live_sim"),bool(a.check))
