# build_championship.tcl — 紫光同创 PDS 2025.2 冲冠全链路综合与时序报告脚本
# 在 D:\FPGA\pds_championship 目录下运行:
#   & "D:\PDS_2025.2\PDS_2025.2-ads\bin\pds_shell.exe" -file build_championship.tcl

create_project stereo_championship.pds -project_type rtl -force -syn_tool ads -in_process
set_arch -family Logos2 -device PG2L200H -speedgrade -6 -package FBB676

add_design {../fpga_core/grid_lut_interp.v}
add_design {../fpga_core/remap_bilinear.v}
add_design {../fpga_core/ad_census7_omni.v}
add_design {../fpga_core/sgm_5path_wta_fused.v}
add_design {../fpga_core/hole_fill_guided.v}
add_design {../fpga_core/ccl_3d_locator.v}
add_design {../fpga_sys/stereo_sync_align.v}
add_design {../fpga_sys/obstacle_5sector.v}
add_design {../fpga_sys/crc16_ccitt.v}
add_design {../fpga_sys/udp_ipg_pacer.v}
add_design {../fpga_sys/udp_packet_framer.v}
add_design {../fpga_sys/turbo_cmap_lut.v}
add_design {../fpga_sys/hdmi_hud_quad.v}
add_design {../fpga_sys/stereo_vision_top.v}
add_design {championship_synth_wrap.v}

add_constraint {championship_synth.fdc}

compile -top_module championship_synth_wrap

synthesize -ads -fanout_guide 32

dev_map
place -gplace_seed 2
route
route_optimize

report_timing
report_power

gen_netlist
gen_bit_stream
