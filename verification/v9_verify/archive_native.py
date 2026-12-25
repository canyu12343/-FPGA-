"""Create a portable bench package from a checked board, without any captures.
Re-extract and verify the archive in isolation before placing it in results_v9.
"""
from pathlib import Path
from datetime import datetime
import tempfile,zipfile,subprocess,json,sys,hashlib,os
import report_io as io

def collect():
    e=io.OUT/"board.json"
    v=json.loads(io.text(e))
    p=v["rtl"]
    current=io.artifacts(p["chain"],p["stream"],[b["project"] for b in v["builds"]])
    io.need(current==v and v["bench_eligible"],"no reviewed bitstream")
    paths={e,Path(__file__).resolve().with_name("report_paths.py"),io.ROOT/"docs/V9_NATIVE_PREVIEW.md",io.ROOT/"docs/OV5640_REAL_CAPTURE_NEXT.md",
           io.ROOT/"docs/OMNISTEREO_V8_BRINGUP.md",io.ROOT/"verification/v8_verify/check_chain.py",
           io.ROOT/"verification/v9_verify/tb_io_chain_v9.sv",io.ROOT/"verification/v9_verify/tb_native_stream_v9.sv",
           io.ROOT/"verification/v9_verify/sim_native_v9.cpp",io.ROOT/"verification/v9_verify/run_native_stream.ps1",
           io.PIN,*io.files()}
    for s in ("build.ps1","build.tcl","sources.txt"):paths.add(io.SRC/s)
    for s in v["bench_tools"]:paths.add(io.ROOT/s)
    for test in (p,*v["builds"]):
        for k in test["evidence"]:paths.add(io.SIM/k)
        if "project" in test:
            paths.add(io.ROOT/test["image"])
            dirs=[test["project"]]
        else:dirs=[p["chain"],p["stream"]]
        for name in dirs:paths.update(f for f in (io.SIM/name/"src").iterdir() if f.is_file())
    kit=io.ROOT/"verification/teammate_field_kit"
    for n in ("teammate_box_capture.py","teammate_calib_capture.py","stereo_source.py","verify_dataset_integrity.py",
              "osv8_source.py","generate_chessboard.py","chessboard_9x6_A4.png","chessboard_9x6_screen.png",
              "run_1_calib_capture.ps1","run_2_box_capture.ps1","run_3_check_captured_data.ps1"):paths.add(kit/n)
    for f in paths:
        io.need(f.resolve().is_relative_to(io.ROOT) and f.is_file() and not
                set(f.relative_to(io.ROOT).parts)&{"captures","01_code","datasets_external"},"bad input")
    return sorted(paths),v

def run():
    paths,v=collect()
    dest=io.OUT/("PG200_capture_"+v["sha256"][:12]+".zip")
    stage=io.SIM/("native_pack_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    stage.mkdir()
    target=stage/dest.name
    with zipfile.ZipFile(target,"x") as z:
        for f in paths:
            zi=zipfile.ZipInfo(f.relative_to(io.ROOT).as_posix(),(2026,1,1,0,0,0))
            z.writestr(zi,f.read_bytes(),compress_type=zipfile.ZIP_DEFLATED)
    test=stage/"extracted"
    with zipfile.ZipFile(target) as z:
        io.need(z.testzip() is None and len(z.namelist())==len(paths),"corrupt archive")
        z.extractall(test)
    def verify(cmd,token):
        p=subprocess.run(cmd,cwd=test,capture_output=True,text=True,encoding="utf8",errors="replace")
        io.need(not p.returncode and token in p.stdout,(p.stderr+p.stdout)[-700:])
    verify([sys.executable,"-s","-B","-X","utf8","verification/v9_verify/report_io.py","--check"],v["sha256"])
    for f in (test/"verification/teammate_field_kit").glob("run_*.ps1"):
        cmd=["pwsh","-NoProfile","-File",str(f),"-HelpOnly"]
        if not f.name.startswith("run_3"):cmd+=["-Mode","osv8"]
        verify(cmd,"usage:")
    if dest.exists():io.need(io.sha(dest)==io.sha(target),"archive exists and differs")
    else:
        with dest.open("xb") as out:out.write(target.read_bytes())
    print("PASS archive, isolated report check and three capture entry points",len(paths),dest,io.sha(dest),flush=True)

if __name__=="__main__":run()
