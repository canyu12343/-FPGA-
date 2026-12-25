"""Exercise the actual OSC9 packet generator and output pins."""
from pathlib import Path
from test_depth_queue import ROOT,BENCH,run
BOARD=ROOT/"hardware/pds_board_vga64/contest_v9"
if __name__=="__main__":
    rtl=[BOARD/f"contest_{k}_v9.v" for k in ("mac","queue","join","stats","crc")]
    rtl+=[ROOT/"hardware/fpga_sys/obstacle_5sector.v",BENCH/"tb_contest_packet_v9.sv"]
    d=run("tb_contest_packet_v9",rtl,[Path(__file__),BENCH/"test_depth_queue.py"])
    (d/"status.txt").write_text("PASS\n")
