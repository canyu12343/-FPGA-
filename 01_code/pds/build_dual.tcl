# sCPU dual-issue build flow: Logos2 PG2L200H-6 FBB676 (Pangu 200Pro+)
set_arch -family Logos2 -device PG2L200H -speedgrade -6 -package FBB676

add_design {vsrc/cpu_core.v}
add_design {vsrc/soc_top.v}
add_design {vsrc/pll45_ip.v}

add_constraint {pds/sCPU.fdc}

compile -top_module soc_top -include_path {vsrc}

# fanout guide 32 fixed the pc-fanout path on the single-issue core
synthesize -ads -fanout_guide 32

dev_map
place
route
route_optimize

report_timing
report_power

gen_netlist
gen_bit_stream
