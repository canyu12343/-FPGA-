# =============================================================================
# build_live_uart_v5.tcl — 盘古 200 (PG2L200H) 实时双目 OV5640 COM9 采集比特流编译脚本
# 特性：硬件 180° 正像翻转 + 主从曝光联锁(AE Lock) + I2C NACK/超时检测 + 160x120 双目 @ 921600 8N2
# 用法：由 run_build_and_prog.ps1 自动调用，输出至 D:/FPGA/.sim_out/board_kit_live_uart/
# =============================================================================
set out_dir "D:/FPGA/.sim_out/board_kit_live_uart"
file mkdir $out_dir
cd $out_dir

create_project live_uart_v5.pds -project_type rtl -force -syn_tool ads -in_process
set_arch -family Logos2 -device PG2L200H -speedgrade -6 -package FBB676

add_design {D:/FPGA/hardware/pds_board_vga64/live_uart_dual/rtl/i2c_master.v}
add_design {D:/FPGA/hardware/pds_board_vga64/live_uart_dual/rtl/ov5640_init_rom_v4.v}
add_design {D:/FPGA/hardware/pds_board_vga64/live_uart_dual/rtl/ov5640_dual_init_sync.v}
add_design {D:/FPGA/hardware/pds_board_vga64/live_uart_dual/rtl/sdp_bram_19200x8.v}
add_design {D:/FPGA/hardware/pds_board_vga64/live_uart_dual/rtl/dvp_down4_capture.v}
add_design {D:/FPGA/hardware/pds_board_vga64/live_uart_dual/rtl/uart_tx_8n2.v}
add_design {D:/FPGA/hardware/pds_board_vga64/live_uart_dual/rtl/dual_ov5640_uart_top.v}

add_constraint {D:/FPGA/hardware/pds_board_vga64/live_uart_dual/pds/live_uart_dual.fdc}

compile -top_module dual_ov5640_uart_top
synthesize -ads
dev_map
place
route
route_optimize
report_timing
gen_bit_stream
