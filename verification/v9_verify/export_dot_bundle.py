"""Build a standalone diagnostic regression. Never publishes anything."""
from datetime import datetime
from pathlib import Path
import argparse,hashlib,io,json,re,subprocess,sys,zipfile
import dot_worker as worker
from dot_worker import sha,require
ROOT=Path(__file__).resolve().parents[2]
SIM=ROOT/".sim_out/v9"
SAVE=ROOT/"verification/board_test_kit/results_v9/dot"
NOTE="""# PG200 | isolated Linux regression

Only synthetic stereo patterns are used. No board, Windows build, project checkout, camera data, credentials, dataset, or PDS license is needed. The firmware profile is diagnostic only. Run from this extracted folder on a Linux worker with Python 3.10+, Verilator 5, GNU make and g++ supporting C++17.

    python3 -B dot_worker.py --check
    python3 -B dot_worker.py --job all --swap --jobs 2 --out dot_result

Use one build for all four scenarios. The --swap option is deliberate. It exercises an alternate physical camera order not covered by the ordinary local invocation. Keep the test and RTL files immutable. A different output directory is required for retries. Individual jobs are clean, short, lock and unplug.

Return dot_result/result.json with embedded simulation logs. If a command fails, stop and return the first error, the version of Verilator and the affected run.log or compile.log. Do not return images, compiled binaries or the entire build tree. Keep the result independent from physical measurements or board timing evidence. Do not modify the thresholds, substitute a software depth estimate, access another repository, or open network sockets.
"""

def snapshot(name):
    require(re.fullmatch(r"depth_\d{8}_\d{6}_\d{3}",name),"unknown snapshot name")
    d=SIM/name
    src=d/"src"
    require((d/"status.txt").read_text().strip()=="failed=0","not a successful depth regression")
    files=(ROOT/"hardware/pds_board_vga64/depth_v9/sources.txt").read_text().splitlines()
    require(len(files)==43 and len(set(files))==43,"source count")
    mapping={}
    for line in files:
        p=(ROOT/line).resolve(strict=True)
        require(p.suffix==".v" and p.relative_to(ROOT/"hardware").parts[0] in ("fpga_sys","fpga_core","pds_board_vga64"),"unapproved source")
        if p.name=="io_clocks_v8.v":continue
        require(sha(p)==sha(src/p.name),"simulation snapshot changed")
        mapping["src/"+p.name]=p.read_bytes()
    for name in ("tb_depth_stream_v9.sv","sim_depth_stream_v9.cpp","dot_worker.py"):
        f=Path(__file__).with_name(name)
        if name!="dot_worker.py":require(sha(f)==sha(src/name),"test changed")
        mapping[name]=f.read_bytes()
    require(len(mapping)==45,"unexpected file set")
    header,rom=worker.table(False)
    profile=(src/"depth_profile.vh").read_text().splitlines()
    require(header.splitlines()[:-1]==profile[:-1] and (src/"grid_boot.hex").read_text()==rom,"grid mismatch")
    mapping["README.md"]=NOTE.encode()
    for key,blob in mapping.items():
        require(not re.search(rb'(?i)[A-Z]:[\\/]|01_code|blind_eval|teammate_field_kit|datasets_external|@gmail\.com|PRIVATE KEY|canyu12343',blob),"unexpected private material in "+key)
    rows={name:hashlib.sha256(blob).hexdigest() for name,blob in mapping.items()}
    mapping["SHA256.json"]=json.dumps(rows,sort_keys=True,indent=2).encode()
    return mapping

def publish(name):
    files=snapshot(name)
    data=io.BytesIO()
    with zipfile.ZipFile(data,"w") as z:
        for f in sorted(files):
            z.writestr(zipfile.ZipInfo(f,(2026,1,1,0,0,0)),files[f],compress_type=zipfile.ZIP_DEFLATED)
    content=data.getvalue()
    folder=SIM/("dot_check_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    folder.mkdir()
    with zipfile.ZipFile(io.BytesIO(content)) as z:
        require(not z.testzip() and set(z.namelist())==set(files),"bad archive")
        z.extractall(folder)
    subprocess.run([sys.executable,"-s","-B","dot_worker.py","--check"],cwd=folder,check=True)
    expected=worker.verify(folder)
    for eye in (False,True):
        hh,rom=worker.table(eye)
        (folder/"depth_profile.vh").write_text(hh,encoding="ascii")
        (folder/"grid_boot.hex").write_text(rom,encoding="ascii")
        veril=Path("D:/cerc01/oss-cad-suite/bin/verilator_bin.exe")
        import os
        env=dict(os.environ,VERILATOR_ROOT="D:/cerc01/oss-cad-suite/share/verilator")
        args=("-Wno-WIDTH -Wno-CASEINCOMPLETE -Wno-UNSIGNED -Wno-CMPCONST -Wno-UNUSED -Wno-DECLFILENAME "
              "-Wno-BLKSEQ -Wno-PINMISSING -Wno-MULTIDRIVEN -Wno-LATCH").split()
        subprocess.run([str(veril),"--lint-only","--top-module","tb_depth_stream_v9","-I.",*args,
                        "tb_depth_stream_v9.sv",*sorted(f for f in files if f.startswith("src/"))],cwd=folder,env=env,check=True)
    SAVE.mkdir(parents=True,exist_ok=True)
    dest=SAVE/("PG200_Dot_"+expected[:12]+".zip")
    if dest.exists():require(dest.read_bytes()==content,"immutable snapshot")
    else:
        with dest.open("xb") as out:out.write(content)
    print(dest,dest.stat().st_size,sha(dest),expected,folder)

if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("project")
    publish(ap.parse_args().project)
