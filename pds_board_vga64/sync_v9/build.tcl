set src [file dirname [info script]]
set seed 1
if {[info exists ::env(SYNC_V9_SEED)]} { set seed $::env(SYNC_V9_SEED) }
puts "SYNC_V9_PLACE_SEED $seed"
create_project dual_uart_sync_v9.pds -project_type rtl -force -syn_tool ads -in_process
set_arch -family Logos2 -device PG2L200H -speedgrade -6 -package FBB676
foreach f [glob $src/*.v] { add_design $f }
add_constraint $src/sync_v9.fdc
compile -top_module dual_uart_sync_v9
synthesize -ads -fanout_guide 32
dev_map
place -gplace_seed $seed
route
route_optimize
report_timing
gen_bit_stream
puts "SYNC_V9_COMPLETE"
