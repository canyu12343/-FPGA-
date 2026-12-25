cfg_connect -ip 127.0.0.1 -port 65420
cfg_scan_chain
cfg_assign_file -file {D:/FPGA/.sim_out/pds_live_uart_dual/prj_tasks/pnr_1/generate_bitstream/dual_ov5640_uart_top.sbit}
cfg_program
