"""Exercise original drain collision and corrected row handshake, including fault paths."""
from pathlib import Path
import json,hashlib
from test_depth_queue import ROOT,BASE,BENCH,run

LIVE=ROOT/"hardware/pds_board_vga64/contest_live_v9"
ORIG=LIVE.with_name("contest_v9")


def check_sources():
    def files(where):return (where/"sources.txt").read_text().splitlines()
    before,after=files(ORIG),files(LIVE)
    gone,added=set(before)-set(after),set(after)-set(before)
    assert gone=={"hardware/pds_board_vga64/contest_v9/"+n for n in ("contest_board_v9.v","contest_path_v9.v")}
    assert added=={"hardware/pds_board_vga64/contest_live_v9/"+n for n in (
        "pair_boundary_v9.v","contest_path_v9.v","latency_uart_v9.v","contest_board_v9.v")}
    assert len(after)==len(set(after))==47 and all((ROOT/p).is_file() for p in after)
    board=(LIVE/"contest_board_v9.v").read_text().split("    wire [159:0] report=")[0]
    board=board.replace("    wire committed;\n    wire [31:0] commit_id,commit_start;\n","")
    board=board.replace("join_errors,committed,commit_id,commit_start);","join_errors);")
    assert board==(ORIG/"contest_board_v9.v").read_text().split("    // One short telemetry record")[0]
    # Check all endpoints consuming the delayed descriptor and constrain the diff.
    new=(LIVE/"contest_path_v9.v").read_text()
    def remove(begin,end):
        nonlocal new
        a=new.index(begin)
        b=new.index(end,a)
        new=new[:a]+new[b:]
    remove("    wire ticket_ok","    always @(posedge clk) begin")
    remove("    // Pair metadata","    line_pair_v9 rows(")
    remove("    assign committed=","    wire [31:0] commits")
    remove(" join_errors,\n    output wire committed","\n);")
    new=new.replace("output [3:0]\n);","output [3:0] join_errors\n);")
    for old,fix in (
        ("tick<=tstamp;","tick<=stamp;"),
        ("clk,rst,ticket_ok,ticket_v,tlseq,trseq,tid,tphase,",
         "clk,rst,allow && booted && !boot_failure,pair_valid,lseq,rseq,pair_id,dline,"),
        ("cancel,commit,allow,tstamp,now_tick,tskew,h_left,h_right,",
         "cancel,commit,allow,stamp,now_tick,skew_ticks,line_l,line_r,"),
        ("commit,cancel,tid,tphase,v,","commit,cancel,pair_id,dline,v,")):
        assert new.count(old)==1
        new=new.replace(old,fix)
    assert new==(ORIG/"contest_path_v9.v").read_text(),"unexpected changes in live path"


def main():
    check_sources()
    top="tb_pair_boundary_v9"
    files=[BENCH/(top+".sv"),BASE/"line_pair_v9.v"]
    aux=[BENCH/"test_depth_queue.py",Path(__file__),LIVE/"contest_path_v9.v",LIVE/"sources.txt"]
    d=run(top,files,aux)
    assert "accepted=0 dropped=2 fault=10" in (d/"run.log").read_text()
    q=run(top,files+[LIVE/"pair_boundary_v9.v"],aux,defines=["-DELASTIC"])
    assert "70 commits, 10 explicit faults, 4 cancellations" in (q/"run.log").read_text()
    print("PASS row pairing control only; no board or throughput claim")
    for folder in d,q:
        (folder/"status.txt").write_text("PASS\n")


if __name__=="__main__":main()
