# sCPU + I2C + vision window + stereo DVP front end + frame store + DDR3 window
# Target: Logos2 PG2L200H-6 FBB676 (Pangu 200Pro+ / MES2L676-200HP)
# P1-4 stage: ddr3_ctrl / AXI master added (behavioural model only in simulation;
# the real controller is wired in the next step).
# Run from D:/scpu_d1 :  pds_shell.exe -file pds/build_cam.tcl
create_project ./sCPU_competition.pds -project_type rtl -force -syn_tool ads -in_process

set_arch -family Logos2 -device PG2L200H -speedgrade -6 -package FBB676

add_design {../sCPU/rtl/cpu_core.v}
add_design {../rtl/soc_top.v}
add_design {../sCPU/rtl/pll45_ip.v}
add_design {../rtl/i2c_master.v}
add_design {../rtl/vis_regs.v}
add_design {../rtl/dvp_rx.v}
add_design {../rtl/stereo_front.v}
add_design {../rtl/frame_grab.v}
add_design {../rtl/frame_store.v}
add_design {../ip_ddr3/ddr3_axi_master.v}
add_design {../ip_ddr3/ddr3_axi_model.v}
add_design {../ip_ddr3/ddr3_ctrl.v}

add_constraint {../constraints/sCPU.fdc}

compile -top_module soc_top -include_path {vsrc}

# fanout guide 32 fixed the pc-fanout path on the single-issue core
synthesize -ads -fanout_guide 32

dev_map
# The CPU critical path (e1_a -> ALU) is placement sensitive on this small
# design; the seed is used as the timing-close knob (see the P0-1 doc).
place -gplace_seed 2
route
route_optimize

report_timing
report_power

gen_netlist
gen_bit_stream
