set src [file dirname [info script]]
set seed 1
if {[info exists ::env(IO_V9_SEED)]} { set seed $::env(IO_V9_SEED) }
puts "IO_V9_PLACE_SEED $seed"
create_project io_v9.pds -project_type rtl -force -syn_tool ads -in_process
set_arch -family Logos2 -device PG2L200H -speedgrade -6 -package FBB676
foreach f [glob $src/*.v] { add_design $f }
add_constraint $src/io_v8.fdc
compile -top_module io_v9
synthesize -ads -fanout_guide 32
dev_map
place -gplace_seed $seed
route
route_optimize
report_timing
gen_bit_stream
puts "IO_V9_COMPLETE"
