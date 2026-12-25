from test_depth_queue import run,ROOT,BASE,BENCH
from pathlib import Path
if __name__=="__main__":
    top="tb_camera_lines_v9"
    files=[BASE/"camera_lines_v9.v",BASE/"line_pair_v9.v",ROOT/"hardware/fpga_sys/pair_timestamp_v6.v",BENCH/(top+".sv")]
    folder=run(top,files,[Path(__file__),BENCH/"test_depth_queue.py"])
    (folder/"status.txt").write_text("PASS\n")
