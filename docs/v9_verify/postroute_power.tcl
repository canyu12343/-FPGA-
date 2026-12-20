# Run only on the copy staged by power_v9.ps1.
# UG990004 §4.107. Use the post-route database and default activity model.
# No VCD, measured toggle profile or board-level power is implied.
set here [file dirname [file normalize [info script]]]
cd $here
set db [file join $here final_pnr.adf]
if {![file exists $db]} {error "No local post-route database"}
create_project estimate.pds -project_type rtl -force -syn_tool ads -in_process
set_arch -family Logos2 -device PG2L200H -speedgrade -6 -package FBB676
puts "OSC9_POWER_POST_ROUTE $db"
report_power -input_db_file $db -force_to_run
puts "OSC9_POWER_DONE"

