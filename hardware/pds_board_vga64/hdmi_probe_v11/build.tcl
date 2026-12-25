set src [file dirname [info script]]
create_project hdmi_probe_v11.pds -project_type rtl -force -syn_tool ads -in_process
set_arch -family Logos2 -device PG2L200H -speedgrade -6 -package FBB676
foreach f [lsort [glob $src/*.v]] { add_design $f }
add_constraint $src/probe.fdc
compile -top_module hdmi_probe_v11
synthesize -ads -fanout_guide 32
dev_map
place -gplace_seed 2
route
route_optimize
report_timing -report_io_datasheet
gen_bit_stream
puts "HDMI_PROBE_COMPLETE"
