"""Minimal A3 job handoff. Never upload a user's workspace or import unverified executables."""
import argparse, csv, hashlib, io, json, re, subprocess, sys, tempfile, zipfile
from pathlib import Path
from compare_frames import ROOT, BASE, frames, require, digest

OUT=ROOT/"verification/board_test_kit/results_v9"
SIM=ROOT/".sim_out/v9"
QUEUE=OUT/"dot"
FROZEN="cloud_a3.py"

def snapshot(key):
    require(re.fullmatch(r"A3_\d{8}_\d{6}_\d{3}",key),"snapshot id")
    trial=OUT/key
    src=SIM/key/"src"
    compiled=(trial/"compiled.txt").read_text(encoding="ascii").splitlines()
    inputs=(trial/"inputs.txt").read_text(encoding="ascii").splitlines()
    with (trial/"hashes.csv").open(encoding="utf-8-sig",newline="") as f:
        manifest={Path(r["Path"]).resolve().relative_to(src.resolve()).as_posix():r["Hash"].lower()
                  for r in csv.DictReader(f)}
    require(set(inputs)==set(manifest) and len(set(compiled))==len(compiled)==23 and
            set(compiled)<=set(inputs) and len(inputs) in (26,27,28),"unexpected inputs")
    require("fpga_sys/grid_commit_v9.v" in compiled,"grid missing")
    files={}
    for k,h in manifest.items():
        require(re.fullmatch(r"(?:fpga_sys|fpga_core)/\w+\.v|docs/v7_verify/(?:sim_720p_verilator_v7\.cpp|production_config_v7\.json)",k),
                "illegal path "+k)
        blob=(src/k).read_bytes()
        require(hashlib.sha256(blob).hexdigest()==h,"source changed "+k)
        if k in compiled or k.startswith("docs/"): files[k]=blob
    files[FROZEN]=Path(__file__).with_name(FROZEN).read_bytes()
    require(len(files)==26,"file count")
    for keyname,blob in files.items():
        require(not re.search(rb'(?i)[A-Z]:[\\/]|01_code|blind_eval|teammate_field_kit|datasets_external|@gmail\.com|PRIVATE KEY|canyu12343',blob),"private "+keyname)
    job={"files":{k:hashlib.sha256(v).hexdigest() for k,v in files.items()},"rtl":compiled}
    files["job.json"]=json.dumps(job,indent=2,sort_keys=True).encode("ascii")
    return files

def pack(key):
    files=snapshot(key)
    data=io.BytesIO()
    with zipfile.ZipFile(data,"w") as z:
        for f in sorted(files):
            z.writestr(zipfile.ZipInfo(f,(2026,1,1,0,0,0)),files[f],compress_type=zipfile.ZIP_DEFLATED)
    fp=hashlib.sha256(files["job.json"]).hexdigest()
    path=QUEUE/("PG200_A3_"+fp[:12]+".zip")
    return path,data.getvalue(),fp

def send(key):
    path,archive,fp=pack(key)
    QUEUE.mkdir(parents=True,exist_ok=True)
    (QUEUE/"return").mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=SIM) as work:
        with zipfile.ZipFile(io.BytesIO(archive)) as z:
            require(z.testzip() is None,"corrupt transfer")
            z.extractall(work)
        subprocess.run([sys.executable,"-s","-B",FROZEN,"--check"],cwd=work,check=True)
    if path.exists():
        require(path.read_bytes()==archive,"name conflict")
    else:
        with path.open("xb") as f:f.write(archive)
    print(path,len(archive),digest(path))

def receive(key,expected,save):
    path,archive,fp=pack(key)
    require(path.read_bytes()==archive,"published zip differs")
    result=QUEUE/"return"/(fp[:12]+".json")
    require(result.stat().st_size<65536 and re.fullmatch("[0-9a-f]{64}",expected) and digest(result)==expected,"check returned SHA first")
    obj=json.loads(result.read_text(encoding="ascii"))
    require(obj["os"]=="Linux" and re.search(r"Verilator [5-9]\.",obj["versions"]["verilator"]) and
            obj["simulation_s"]>0 and obj["build_s"]>0 and obj["command_frames"]==30 and obj["manifest"]==fp,"job metadata")
    cfg=json.loads((SIM/key/"src/docs/v7_verify/production_config_v7.json").read_text())
    require(obj["params"]==[f"-G{k}={v}" for k,v in cfg.items()]+["-GFB_MODE_II2=0"],"compile params")
    log=obj["run_log"].encode("ascii")
    require(hashlib.sha256(log).hexdigest()==obj["run_sha256"] and
            len(log.splitlines())==31 and log.splitlines()[0]==b"grid=identity epoch=1 crc=5a0a959d verified=1 commit_wait=3730","run log")
    trial=OUT/key
    expected_log,_=frames(BASE)
    with tempfile.TemporaryDirectory(dir=SIM) as tmp:
        received=Path(tmp)
        (received/"status.txt").write_text("failed=0\n")
        (received/"swap1_II1_run.log").write_bytes(log)
        require(frames(received)[0]==expected_log,"all 30 reference rows must match")
    proof=dict(manifest=fp,archive_sha256=digest(path),result_sha256=expected,run_sha256=obj["run_sha256"],
               reference=digest(BASE/"swap1_II1_run.log"),build_s=obj["build_s"],simulation_s=obj["simulation_s"],versions=obj["versions"])
    if save:
        for f,b in [("swap1_II1_run.log",log),("dot_receipt.json",json.dumps(proof,indent=2).encode()),("status.txt",b"failed=0\n")]:
            dest=trial/f
            if dest.exists():
                require(dest.read_bytes()==b,"immutable "+f)
            else:
                with dest.open("xb") as out:out.write(b)
    print("PASS 30 frames matched independent V8 including all counts, CRC and grid. SHA-256",proof)

if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("trial")
    ap.add_argument("--receive",metavar="SHA256")
    ap.add_argument("--save",action="store_true")
    a=ap.parse_args()
    if a.receive:receive(a.trial,a.receive,a.save)
    else:send(a.trial)

