"""Sensor VTS and lock checks. The geometry budget tests live in test_precision.py."""
from pathlib import Path
from test_depth_queue import run, ROOT, BENCH


if __name__ == "__main__":
    top = "tb_precision_v9"
    out = run(top, [ROOT/"hardware/fpga_sys/vts_servo_fine_v9.v", BENCH/(top+".sv")],
              [Path(__file__), BENCH/"test_depth_queue.py"])
    log = (out/"run.log").read_text()
    assert log.count("PASS ") == 3
    assert "trials=2462 verified_transactions=4748" in log
    assert "4-pair hysteresis" in log and "both timeouts" in log
    (out/"status.txt").write_text("PASS\n")
