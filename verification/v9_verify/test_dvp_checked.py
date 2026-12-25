"""Exercise the independent capture fence. Also elaborate the actual board top."""
import os,subprocess
from pathlib import Path
from test_depth_queue import ROOT,BENCH,run,TOOLS

if __name__=="__main__":
    board=ROOT/"hardware/pds_board_vga64/sync_v9"
    src=[ROOT/line for line in (board/"sources.txt").read_text().splitlines()]
    top="tb_dvp_checked_v9"
    out=run(top,src+[BENCH/(top+".sv")],[BENCH/"test_depth_queue.py",Path(__file__),
             board/"sources.txt",board/"sync_v9.fdc",board/"build.tcl",board/"build.ps1"])
    env=dict(os.environ)
    env["PATH"]=str(TOOLS/"bin")+";"+str(TOOLS/"lib")+";"+env["PATH"]
    with (out/"elaborate.log").open("xb") as log:
        subprocess.run([str(TOOLS/"bin/iverilog.exe"),"-g2012","-s","dual_uart_sync_v9","-tnull",
                        *[str(out/"src"/p.name) for p in src]],check=True,stdout=log,stderr=subprocess.STDOUT,env=env)
    (out/"status.txt").write_text("PASS\n")
