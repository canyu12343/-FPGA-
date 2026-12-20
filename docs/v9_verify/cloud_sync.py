"""Dot Linux worker. Execute a sealed pin-driven D603 build, with no hardware."""
from pathlib import Path
import argparse,base64,hashlib,json,platform,re,subprocess,time

ROOT=Path(__file__).resolve().parent
OUT=ROOT/"sync_result"
def sha(b):return hashlib.sha256(b).hexdigest()
def need(ok,tag):
    if not ok:raise ValueError(tag)

def verify():
    raw=(ROOT/"job.json").read_bytes()
    job=json.loads(raw)
    files=job["files"]
    need(len(files)==22 and len(job["rtl"])==20 and
         set(job["rtl"])|{"cloud_sync.py","sim_sync_system_v9.cpp"}==set(files),"file set")
    for name,h in files.items():
        need(re.fullmatch(r"[a-zA-Z0-9_]+\.(v|sv|py|cpp)",name) and
             sha((ROOT/name).read_bytes())==h,"source "+name)
    return sha(raw),job["rtl"]

def run():
    ps=argparse.ArgumentParser()
    ps.add_argument("--jobs",default=2,type=int,choices=[1,2])
    ps.add_argument("--check",action="store_true")
    a=ps.parse_args()
    fingerprint,rtl=verify()
    print("Verified",fingerprint,flush=True)
    if a.check:return
    need(platform.system()=="Linux","cloud Linux only")
    versions={cmd:subprocess.check_output([cmd,"--version"],text=True).splitlines()[0] for cmd in ("verilator","g++","make")}
    need(re.match("Verilator [5-9][.]",versions["verilator"]),"Verilator 5+")
    OUT.mkdir()
    build=OUT/"obj"
    switches="WIDTH CASEINCOMPLETE UNSIGNED CMPCONST UNUSED UNOPTFLAT DECLFILENAME BLKSEQ PINMISSING MULTIDRIVEN LATCH".split()
    top="tb_sync_system_v9"
    cmd=["verilator","--cc","--exe","--build","-j",str(a.jobs),"--Mdir",str(build),
         "--top-module",top,"-CFLAGS","-std=c++17","-MAKEFLAGS","OPT_FAST=-O2",
         *["-Wno-"+w for w in switches],*rtl,str(ROOT/"sim_sync_system_v9.cpp")]
    result=dict(manifest=fingerprint,versions=versions,os="Linux",jobs=a.jobs,cases={})
    start=time.monotonic()
    with (OUT/"compile.log").open("xb") as f:
        p=subprocess.run(cmd,cwd=ROOT,stdout=f,stderr=subprocess.STDOUT)
    result.update(build_s=round(time.monotonic()-start,3),build_rc=p.returncode)
    print("Compile",p.returncode,result["build_s"],flush=True)
    if p.returncode:
        result["errors"]=(OUT/"compile.log").read_text(errors="replace")[-4200:]
    else:
        # The first job deliberately truncates one line. Reacquire and
        # verify two replays. The second is the full 15 replay sequence.
        for bad in (1,0):
            path=OUT/str(bad)
            path.mkdir()
            start=time.monotonic()
            with (path/"run.log").open("xb") as f:
                p=subprocess.run([str(build/("V"+top)),str(bad)],cwd=path,stdout=f,stderr=subprocess.STDOUT)
            dur=round(time.monotonic()-start,3)
            log=(path/"run.log").read_text(encoding="utf8",errors="replace")[-4096:]
            wire=(path/"sync.bin").read_bytes() if (path/"sync.bin").exists() else b""
            need(len(wire)<20000,"wire too large")
            disp=(path/"depth_q6.bin").read_bytes() if (path/"depth_q6.bin").exists() else b""
            result["cases"][bad]=dict(rc=p.returncode,seconds=dur,run=log,wire=base64.b64encode(wire).decode(),
                                       wire_sha256=sha(wire),depth_sha256=sha(disp),depth_bytes=len(disp))
            print(bad,dur,log[-360:],flush=True)
            if p.returncode and "REJECT" not in log:break
    path=OUT/"sync.json"
    path.write_text(json.dumps(result,indent=2),encoding="ascii")
    print("Result",path,sha(path.read_bytes()),flush=True)
    if p.returncode or any(d["rc"] for d in result["cases"].values()):raise SystemExit(1)
if __name__=="__main__":run()
