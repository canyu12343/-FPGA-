"""Two independent simulator driver fixtures. Run only in extracted kit."""
from pathlib import Path
import argparse, csv, hashlib, json, os, platform, re, subprocess, sys, time
BASE=Path(__file__).resolve().parent

def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()

def verify(folder):
    manifest=folder/"SHA256.json"
    rows=json.loads(manifest.read_bytes())
    if len(rows)!=46:raise ValueError("expected 46 members")
    for f,h in rows.items():
        p=(folder/f).resolve(strict=True)
        if folder not in p.parents or digest(p)!=h:raise ValueError(f)
    return digest(manifest),rows

def call(name,kind):
    work=BASE/name
    command=[sys.executable,"-B","-u","dot_worker.py","--job",kind,"--swap","--jobs","2","--out","dot_result"]
    before,rows=verify(work)
    if (work/"dot_result").exists():raise FileExistsError(name)
    start=time.monotonic()
    env=dict(os.environ,PYTHONUNBUFFERED="1")
    result=subprocess.run(command,cwd=work,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
    run_s=round(time.monotonic()-start,3)
    if before!=verify(work)[0]:raise ValueError("input change")
    build=work/"dot_result"
    compile_file=build/"compile.log"
    raw={"manifest":before,"exit":result.returncode,"seconds":run_s,
         "stdout":result.stdout.decode(errors="replace")[-1800:],
         "run":{p.parent.name:p.read_text(errors="replace") for p in sorted(build.glob("*/run.log"))}}
    if compile_file.exists():
        raw["compile_sha"]=digest(compile_file)
        if not raw["run"]:raw["error"]=compile_file.read_text(errors="replace")[-1800:]
    if (build/"result.json").exists():
        raw["result"]=json.loads((build/"result.json").read_bytes())
    print(name,before,result.returncode,run_s,flush=True)
    return raw

def main(check):
    old,one=verify(BASE/"trace")
    new,two=verify(BASE/"ports")
    delta=sorted(k for k in one if one[k]!=two[k])
    if delta!=["src/ov5640_dual_init_sync.v","src/phy_v8.v","src/vts_servo_v7.v","tb_depth_stream_v9.sv"]:
        raise ValueError("Only declared simulation boundary changes allowed.")
    print(old,new,delta,flush=True)
    if check:return
    if platform.system()!="Linux":raise EnvironmentError("Linux job only")
    out=BASE/"io_compare.json"
    if out.exists():raise FileExistsError("new directory required")
    data={"driver":digest(Path(__file__)),"os":platform.system(),"tool":subprocess.check_output(["verilator","--version"],text=True).strip(),"differences":delta}
    data["trace"]=call("trace","clean")
    data["ports"]=call("ports","all")
    with out.open("x",encoding="ascii") as f:json.dump(data,f,ensure_ascii=True,indent=2)
    print("Return io_compare.json",out.stat().st_size,digest(out))
    if data["ports"]["exit"]!=0:return 1
    return 0

if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check",action="store_true")
    sys.exit(main(parser.parse_args().check))

