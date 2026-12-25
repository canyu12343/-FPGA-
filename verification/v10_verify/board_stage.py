"""Produce a separate V10 board experiment from the signed GBE source list.

No field calibration, bitstream generation, programmer or speed changes.
The two substituted stages are cycle-checked against the previous RTL.
"""
from pathlib import Path
import re,hashlib,subprocess as sp,json,sys,csv
ROOT=Path(__file__).resolve().parents[2]
BASE=ROOT/".sim_out/pds_v10"
RTL=ROOT/"hardware/pds_board_vga64"
REF=ROOT/".sim_out/v9/gbe_pds_20261220_201058_828"
def need(condition,reason):
    if not condition:raise ValueError(reason)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def read(p):return p.read_text(encoding="utf-8-sig")
def write(f,b):
    with f.open("xb") as out:out.write(b)
def job(run):
    need(re.fullmatch(r"board_\d{8}_\d{6}_\d{3}_s[123]",run),"bad run")
    return BASE/run
def proof(key):
    need(re.fullmatch(r"board_io_\d{8}_\d{6}_\d{3}",key),"invalid equivalence run")
    folder=ROOT/".sim_out/v10"/key
    log=read(folder/"run.log")
    need(read(folder/"status.txt").strip()=="PASS" and log.endswith("PASS all cycles\n"),"I/O test not complete")
    with (folder/"hashes.csv").open(encoding="utf-8-sig",newline="") as stream:
        rows=list(csv.DictReader(stream))
    current=[Path(__file__).parent,RTL/"contest_v9",RTL/"contest_v10"]
    result={}
    for r in rows:
        p=Path(r["Path"]).resolve()
        f,=[d/p.name for d in current if (d/p.name).is_file()]
        need(p.parent==folder/"src" and sha(f)==sha(p)==r["Hash"].lower(),"changed equality test")
        result[f.name]=sha(p)
    need(len(result)==9 and {"contest_queue_v10.v","contest_view_v10.v"}.issubset(result),"missing checks")
    return dict(id=key,log=sha(folder/"run.log"),sources=result)

def baseline():
    root=RTL/"gbe_v9"
    files=[ROOT/s for s in read(root/"sources.txt").splitlines() if s.strip()]
    files.extend((root/"build.tcl",RTL/"io_v8/io_v8.fdc"))
    old={p.name:sha(p) for p in files}
    need(len(old)==len(files)==49 and all(sha(REF/"src"/k)==v for k,v in old.items()),"different GBE reference")
    return {p.name:p for p in files}
def transform(key):
    files=baseline()
    prior=proof(key)
    out={name:p.read_bytes() for name,p in files.items()}
    top="contest_path_v9.v"
    for stem in ("contest_view","contest_queue"):
        src=stem+"_v9"
        dst=stem+"_v10"
        need(out[top].count(src.encode())==1,"different hierarchy")
        out[top]=out[top].replace(src.encode(),dst.encode())
        out.pop(src+".v")
        p=RTL/"contest_v10"/(dst+".v")
        need(sha(p)==prior["sources"][p.name],"untested RTL")
        out[p.name]=p.read_bytes()
    tcl=out["build.tcl"].decode("utf-8-sig")
    need(tcl.count("gen_bit_stream")==1 and tcl.count("report_timing -report_io_datasheet")==1,"build flow")
    out["build.tcl"]=tcl.replace("gen_bit_stream","").replace("GBE_V9_COMPLETE","V10_BOARD_TIMING_COMPLETE").encode()
    return out,prior
def receipt(d):
    src=d/"src"
    meta=json.loads((d/"source.json").read_bytes())
    current,verified=transform(meta["proof"]["id"])
    need(meta["proof"]==verified and meta["seed"]==int(d.name[-1]) and meta["run"]==d.name,"wrong job")
    need(meta["hashes"]=={p.name:sha(p) for p in src.iterdir()} and
         all((src/name).read_bytes()==b for name,b in current.items()),"snapshot changed")
    need(meta["creator"]==sha(Path(__file__)) and len(list(src.glob("*.v")))==47,"creator changed")
    identity=json.loads((src/"depth_profile.json").read_bytes())
    need(identity["mode"]=="diagnostic_identity" and identity["params"]["BUF_ROWS"]==16 and
         identity["epoch"]==1 and not identity["camera"] and not identity["wire_id"] and not identity["swap"],
         "unexpected profile")
    need((src/"grid_boot.hex").as_posix() in read(src/"depth_profile.vh") and
          read(src/"depth_profile.vh").splitlines()[:-1]==read(REF/"src/depth_profile.vh").splitlines()[:-1] and
          read(src/"grid_boot.hex").splitlines()==read(REF/"src/grid_boot.hex").splitlines(),"different grid")
    return meta
def stage(d,key):
    inputs,prior=transform(key)
    src=d/"src"
    src.mkdir(parents=True,exist_ok=False)
    for name,b in inputs.items():write(src/name,b)
    sp.run([sys.executable,"-s","-B","-X","utf8",str(ROOT/"verification/v9_verify/build_depth_profile.py"),
            str(src),"--epoch","1","--rows","16"],check=True,cwd=ROOT)
    meta=dict(creator=sha(Path(__file__)),run=d.name,seed=int(d.name[-1]),core_only=False,field_verified=False,
               bitstream=False,hashes={p.name:sha(p) for p in src.iterdir()},proof=prior)
    write(d/"source.json",json.dumps(meta,sort_keys=True,indent=2).encode())
    receipt(d)
if __name__=="__main__":
    directory=job(sys.argv[1])
    if len(sys.argv)==3:stage(directory,sys.argv[2])
    else:receipt(directory)
    print(directory,"verified",flush=True)
