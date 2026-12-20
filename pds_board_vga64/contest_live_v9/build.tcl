set src [file dirname [info script]]
set seed 1
if {[info exists ::env(LIVE_V9_SEED)]} { set seed $::env(LIVE_V9_SEED) }
puts "LIVE_V9_PLACE_SEED $seed"
create_project contest_board_v9.pds -project_type rtl -force -syn_tool ads -in_process
set_arch -family Logos2 -device PG2L200H -speedgrade -6 -package FBB676
foreach f [glob $src/*.v] { add_design $f }
add_constraint $src/io_v8.fdc
compile -top_module contest_board_v9
synthesize -ads -fanout_guide 32
dev_map
place -gplace_seed $seed
route
route_optimize
# Also report pin-level setup/hold and clock-to-out from the routed device.
# External device limits and trace delays still have to be verified separately.
report_timing -report_io_datasheet
gen_bit_stream
puts "LIVE_V9_COMPLETE"
