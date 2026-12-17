# try another placement seed (timing close knob, see the acceptance doc)
open_project D:/scpu_d1/sCPU_i2c.pds

place -force_to_run -gplace_seed 7
route -force_to_run
route_optimize -force_to_run

report_timing
gen_bit_stream
