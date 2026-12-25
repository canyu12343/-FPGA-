"""Two delayed SCCB endpoints, no forced signals. No hardware access."""
from test_depth_queue import run,ROOT,BENCH
from pathlib import Path
if __name__=="__main__":
    p=ROOT/"hardware/pds_board_vga64/live_uart_dual/rtl"
    files=[p/k for k in ("i2c_master.v","ov5640_init_rom_v4.v","ov5640_dual_init_sync.v")]
    files += [ROOT/"hardware/fpga_sys/vts_servo_v7.v",ROOT/"hardware/fpga_sys/pair_timestamp_v6.v",BENCH/"tb_sccb_sensor_v9.sv",BENCH/"tb_control_v9.sv"]
    files.append(ROOT/"hardware/fpga_sys/vts_servo_fine_v9.v")
    for fine in (1,0):
        out=run("tb_control_v9",files,[Path(__file__),BENCH/"test_depth_queue.py"],
                [f"-Ptb_control_v9.FINE={fine}","-Ptb_control_v9.RATIO=2"])
        log=(out/"run.log").read_text()
        assert log.count("PASS servo ticks=")==2 and "PASS injected VTS" in log and "PASS true control path" in log
        assert f"ratio=2 fine={fine}" in log
        (out/"status.txt").write_text("PASS\n")

