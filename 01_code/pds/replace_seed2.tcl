# re-run place & route with a different placement seed, then regenerate the
# bitstream.  The CPU critical path (e1_a -> ALU) is placement sensitive on this
# small design, so the seed is used as a cheap timing-close knob.
open_project D:/scpu_d1/sCPU_i2c.pds

place -force_to_run -gplace_seed 2
route -force_to_run
route_optimize -force_to_run

report_timing
gen_bit_stream
