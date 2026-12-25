create_project live_uart_dual.pds -project_type rtl -force -syn_tool ads -in_process
set_arch -family Logos2 -device PG2L200H -speedgrade -6 -package FBB676

add_design {D:/FPGA/hardware/pds_board_vga64/live_uart_dual/rtl/i2c_master.v}
add_design {D:/FPGA/hardware/pds_board_vga64/live_uart_dual/rtl/ov5640_init_rom.v}
add_design {D:/FPGA/hardware/pds_board_vga64/live_uart_dual/rtl/ov5640_dual_init.v}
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
report_timing
gen_bit_stream
