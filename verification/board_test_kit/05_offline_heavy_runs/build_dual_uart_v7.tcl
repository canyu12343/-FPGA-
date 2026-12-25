# =============================================================================
# build_dual_uart_v7.tcl — 盘古 200 (PG2L200H) 进阶板载固件编译脚本 (dual_uart_v7)
# 功能：双目采集 + 原子冻结帧 + 片内 D32 Q6 立体匹配重放 + 58B CRC16 硬件诊断
# =============================================================================
set out_dir $::env(V7_UART_DIR)
file mkdir $out_dir
cd $out_dir

create_project dual_uart_v7.pds -project_type rtl -force -syn_tool ads -in_process
set_arch -family Logos2 -device PG2L200H -speedgrade -6 -package FBB676

add_design {D:/FPGA/hardware/pds_board_vga64/live_uart_dual/rtl/i2c_master.v}
add_design {D:/FPGA/hardware/pds_board_vga64/live_uart_dual/rtl/ov5640_init_rom_v4.v}
add_design {D:/FPGA/hardware/pds_board_vga64/live_uart_dual/rtl/ov5640_dual_init_sync.v}
add_design {D:/FPGA/hardware/pds_board_vga64/live_uart_dual/rtl/dvp_down4_fb_v61.v}
add_design {D:/FPGA/hardware/pds_board_vga64/live_uart_dual/rtl/uart_tx_8n2.v}
add_design {D:/FPGA/hardware/fpga_sys/crc16_ccitt.v}
add_design {D:/FPGA/hardware/fpga_sys/pair_timestamp_v6.v}
add_design {D:/FPGA/hardware/fpga_sys/vts_servo_v7.v}
add_design {D:/FPGA/hardware/fpga_core/ad_census7_omni.v}
add_design {D:/FPGA/hardware/fpga_core/fwd_line_swap_v5.v}
add_design {D:/FPGA/hardware/fpga_core/sgm_feedback_v5.v}
add_design {D:/FPGA/hardware/fpga_core/sgm_feedback_v6.v}
add_design {D:/FPGA/hardware/fpga_core/sgm_5path_wta_fused.v}
add_design {D:/FPGA/hardware/fpga_sys/rect_join_v6.v}
add_design {D:/FPGA/hardware/fpga_sys/uart_depth_replay_v6.v}
add_design {D:/FPGA/hardware/pds_board_vga64/live_uart_dual/rtl/dual_uart_v7.v}

add_constraint {D:/FPGA/hardware/pds_board_vga64/live_uart_dual/pds/live_uart_dual.fdc}

compile -top_module dual_uart_v7
synthesize -ads -fanout_guide 32
dev_map
place
route
route_optimize
report_timing
gen_bit_stream
