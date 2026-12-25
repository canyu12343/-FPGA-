"""Rehearse same-rig assembly from an index-only checkout. No hardware access.

Select source and the published same-camera calibration only. No baseline,
pictures, archived simulations or previous lab records are copied.
"""
from pathlib import Path
import os,sys,subprocess,json,hashlib,datetime,re,shutil
ROOT=Path(__file__).resolve().parents[2]
BASE=ROOT/".sim_out/v11"
PRODUCT="hardware/pds_board_vga64/contest_v11/same_camera/"
COMPONENTS=("verification/v9_verify/","verification/v10_verify/","verification/v11_verify/","software/host_pc/","verification/sim_python/")
TYPES={".py",".cpp",".hpp",".h",".c",".js",".cjs",".html",".css",".ps1",".v",".sv",".cmd"}


def git(*args,data=None):
    return subprocess.run(["git",*args],cwd=ROOT,input=data,check=True,stdout=subprocess.PIPE).stdout


def selected():
    archive=json.loads(git("show",":"+PRODUCT+"assembly.json"))
    files={"hardware/"+r["src"] for r in archive["files"]}|{PRODUCT+v for v in ("apply.diff","assembly.json","expected.json")}
    files.update(("verification/"+archive["sensor"],"verification/teammate_field_kit/verify_dataset_integrity.py",
           "verification/teammate_field_kit/same_rig/binding.json",".gitattributes",
           "software/launchers/Open_Metric_Station.cmd","software/launchers/Restore_PG200_SRAM.cmd"))
    pool=set(git("ls-files","-z","--",*COMPONENTS).decode("utf8").split("\0"))
    files.update(n for n in pool if n.startswith(COMPONENTS) and Path(n).suffix in TYPES)
    for f in files:
        if not re.fullmatch(r"[\w./ -]+",f) or ".." in f or f.startswith(("01_code","datasets_external","/")):
            raise ValueError("unsupported source path "+f)
    return sorted(files)


def run():
    check=BASE/("rehearsal_"+datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    if check.resolve()!=check:raise ValueError("root")
    check.mkdir(exist_ok=False,parents=True)
    manifest=selected()
    print(check.name,len(manifest),"files",flush=True)
    encoded=("\0".join(manifest)+"\0").encode("utf8")
    git("checkout-index","--prefix="+check.as_posix()+"/","-z","--stdin",data=encoded)
    copies={p.relative_to(check).as_posix() for p in check.rglob("*") if p.is_file()}
    if set(manifest)!=copies or (check/".sim_out").exists():raise ValueError("dirty rehearsal")
    p=hashlib.sha256()
    for f in manifest:
        p.update(f.encode()+b"\0"+hashlib.sha256((check/f).read_bytes()).digest())
    env=dict(os.environ,PG200_LOCAL_IP="192.168.77.1",PG200_LOCAL_MAC="0200000000fd",
             OPENBLAS_NUM_THREADS="1",OMP_NUM_THREADS="1")
    env.pop("PYTHONPATH",None)
    if "IVERILOG" not in env:
        env["IVERILOG"]=shutil.which("iverilog.exe") or str(Path(env.get("PG200_OSS","D:/cerc01/oss-cad-suite"))/"bin/iverilog.exe")
    def py(*args):
        out=subprocess.run([sys.executable,"-s","-B","-X","utf8","-u",*args],check=True,cwd=check,env=env,
                        stdout=subprocess.PIPE,timeout=300).stdout.decode("utf8").strip()
        if out:print(out.splitlines()[-1],flush=True)
        return out
    d="verification/v11_verify/"
    k=py(d+"portable_e97.py","--stage","3")
    if not re.fullmatch(r"rebuild_\d{8}_\d{6}_\d{6}_s3",k):raise ValueError("invalid rehearsal")
    py(d+"portable_e97.py","--verify",k)
    py(d+"portable_pins.py","stage",k)
    py(d+"prepare_station.py","--kernels-only")
    py("-c",'''import sys,os
from pathlib import Path
here=Path.cwd().resolve()
sys.path.insert(0,str(here/"verification/v11_verify"))
import portable_pins as pins
import live_binding,bringup,rebuild_gate,workstation
from geometry_v11 import (dashboard,grid_cache,table_native,face_native,recovery_profile,
                          same_exposure,field_window,queued_reader,radiometry,bench_monitor,bench_solid)
from geometry_v10 import box_native_v10,q6_regions,q6_witness
from contest_native_v9 import library
assert all(f.attach() for f in (table_native,grid_cache,face_native,box_native_v10,radiometry))
assert library()
assert q6_regions.loaded() and q6_witness.loaded()
assert len(pins.stimuli())==640*480*2*5
assert all(x.ROOT==here for x in (grid_cache,live_binding,box_native_v10))
for pkg in (live_binding,bringup,workstation,dashboard,recovery_profile,rebuild_gate):
    assert Path(pkg.__file__).resolve().is_relative_to(here)
assert not live_binding.ACTIVE.exists()
print("PASS clean geometry, native libraries, sensor stimulus, FPGA source and host imports")''')
    print("CHECKOUT",p.hexdigest())
    print("No prior receipts used. Synthetic destination only, no programming or networking.")


if __name__=="__main__":run()
