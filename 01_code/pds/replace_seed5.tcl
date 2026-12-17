# try placement seed 5 (same netlist, timing-close experiment)
open_project D:/scpu_d1/sCPU_i2c.pds

place -force_to_run -gplace_seed 5
route -force_to_run
route_optimize -force_to_run

report_timing
gen_bit_stream
