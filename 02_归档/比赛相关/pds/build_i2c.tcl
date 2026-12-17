# sCPU + I2C/SCCB master build flow: Logos2 PG2L200H-6 FBB676 (Pangu 200Pro+)
# P0-1: i2c_master added on top of the verified RV32IM SoC.
# Run from D:/scpu_d1 :  pds_shell.exe -file pds/build_i2c.tcl
create_project ./sCPU_competition.pds -project_type rtl -force -syn_tool ads -in_process

set_arch -family Logos2 -device PG2L200H -speedgrade -6 -package FBB676

add_design {../sCPU/rtl/cpu_core.v}
add_design {../rtl/soc_top.v}
add_design {../sCPU/rtl/pll45_ip.v}
add_design {../rtl/i2c_master.v}

add_constraint {../constraints/sCPU.fdc}

compile -top_module soc_top -include_path {vsrc}

# fanout guide 32 fixed the pc-fanout path on the single-issue core
synthesize -ads -fanout_guide 32

dev_map
# The CPU critical path (e1_a -> ALU) is placement sensitive on this small
# design; the seed is used as the timing-close knob (see the acceptance doc).
place -gplace_seed 2
route
route_optimize

report_timing
report_power

gen_netlist
gen_bit_stream
