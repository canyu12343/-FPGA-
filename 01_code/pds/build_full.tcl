# sCPU + I2C + vision window + DVP front end + frame store + DDR3 controller
# Target: Logos2 PG2L200H-6 FBB676 (Pangu 200Pro+ / MES2L676-200HP)
# P1-4 stage: real Pango DDR3 controller wired in (74 IP files).
# Run from D:/scpu_d1 :  pds_shell.exe -file pds/build_full.tcl
create_project D:/scpu_d1/sCPU_full.pds -project_type rtl -force -syn_tool ads -in_process

set_arch -family Logos2 -device PG2L200H -speedgrade -6 -package FBB676

add_design {vsrc/cpu_core.v}
add_design {vsrc/soc_top.v}
add_design {vsrc/pll45_ip.v}
add_design {vsrc/i2c_master.v}
add_design {vsrc/vis_regs.v}
add_design {vsrc/dvp_rx.v}
add_design {vsrc/stereo_front.v}
add_design {vsrc/frame_grab.v}
add_design {vsrc/frame_store.v}
add_design {vsrc/ddr3_axi_master.v}
add_design {vsrc/ddr3_axi_model.v}
add_design {vsrc/ddr3_ctrl.v}
add_design {vsrc/ddr3_core.v}
add_design {vsrc/cdc_fifo.v}
add_design {vsrc/line_buf7.v}
add_design {vsrc/row_fetch.v}
add_design {vsrc/census7.v}
add_design {vsrc/stereo_match.v}
add_design {vsrc/match_engine.v}
add_design {vsrc/ddr3_ip/ddr3_test.v}
add_design {vsrc/ddr3_ip/ddr3_test_ddrphy_top.v}
add_design {vsrc/ddr3_ip/ddr3_test_slice_top_v1_10.v}
add_design {vsrc/ddr3_ip/ips2l_ddrphy_calib_mux_v1_0.vp}
add_design {vsrc/ddr3_ip/ips2l_ddrphy_calib_top_v1_10.vp}
add_design {vsrc/ddr3_ip/ips2l_ddrphy_control_path_adj_v1_10.vp}
add_design {vsrc/ddr3_ip/ips2l_ddrphy_cpd_ctrl_v1_3.vp}
add_design {vsrc/ddr3_ip/ips2l_ddrphy_cpd_lock_v1_0.vp}
add_design {vsrc/ddr3_ip/ips2l_ddrphy_data_slice_dqs_gate_cal_v1_10.vp}
add_design {vsrc/ddr3_ip/ips2l_ddrphy_data_slice_v1_10.vp}
add_design {vsrc/ddr3_ip/ips2l_ddrphy_data_slice_wrcal_v1_10.vp}
add_design {vsrc/ddr3_ip/ips2l_ddrphy_data_slice_wrlvl_v1_10.vp}
add_design {vsrc/ddr3_ip/ips2l_ddrphy_dfi_v1_3.vp}
add_design {vsrc/ddr3_ip/ips2l_ddrphy_dll_update_ctrl_v1_3.vp}
add_design {vsrc/ddr3_ip/ips2l_ddrphy_dqs_gate_coarse_cal_v1_0.vp}
add_design {vsrc/ddr3_ip/ips2l_ddrphy_dqs_rddata_align_v1_10.vp}
add_design {vsrc/ddr3_ip/ips2l_ddrphy_dqsi_rdel_cal_v1_3.vp}
add_design {vsrc/ddr3_ip/ips2l_ddrphy_drift_ctrl_v1_0.vp}
add_design {vsrc/ddr3_ip/ips2l_ddrphy_eyecal_v1_5.vp}
add_design {vsrc/ddr3_ip/ips2l_ddrphy_gate_update_ctrl_v1_3.vp}
add_design {vsrc/ddr3_ip/ips2l_ddrphy_gatecal_v1_10.vp}
add_design {vsrc/ddr3_ip/ips2l_ddrphy_gpll_phase_v1_0.vp}
add_design {vsrc/ddr3_ip/ips2l_ddrphy_gpll_v1_3.vp}
add_design {vsrc/ddr3_ip/ips2l_ddrphy_info_v1_0.vp}
add_design {vsrc/ddr3_ip/ips2l_ddrphy_init_v1_0.vp}
add_design {vsrc/ddr3_ip/ips2l_ddrphy_main_ctrl_v1_10.vp}
add_design {vsrc/ddr3_ip/ips2l_ddrphy_ppll_v1_0.vp}
add_design {vsrc/ddr3_ip/ips2l_ddrphy_rdcal_v1_10.vp}
add_design {vsrc/ddr3_ip/ips2l_ddrphy_reset_ctrl_v1_3.vp}
add_design {vsrc/ddr3_ip/ips2l_ddrphy_rst_clk_phase_adj_v1_0.vp}
add_design {vsrc/ddr3_ip/ips2l_ddrphy_rst_debounce_v1_0.vp}
add_design {vsrc/ddr3_ip/ips2l_ddrphy_slice_rddata_align_v1_0.vp}
add_design {vsrc/ddr3_ip/ips2l_ddrphy_training_ctrl_v1_0.vp}
add_design {vsrc/ddr3_ip/ips2l_ddrphy_upcal_v1_0.vp}
add_design {vsrc/ddr3_ip/ips2l_ddrphy_wdata_path_adj_v1_10.vp}
add_design {vsrc/ddr3_ip/ips2l_ddrphy_wrcal_v1_7.vp}
add_design {vsrc/ddr3_ip/ips2l_ddrphy_wrlvl_v1_0.vp}
add_design {vsrc/ddr3_ip/ips2l_distributed_fifo_ctr_v1_0.vp}
add_design {vsrc/ddr3_ip/ips2l_distributed_fifo_v1_0.vp}
add_design {vsrc/ddr3_ip/ips2l_distributed_fifo_v1_0_distributed_fifo_v1_0.vp}
add_design {vsrc/ddr3_ip/ips2l_distributed_sdpram_v1_0_distributed_fifo_v1_0.vp}
add_design {vsrc/ddr3_ip/ips2l_mcdq_apb_cross_v1_2.vp}
add_design {vsrc/ddr3_ip/ips2l_mcdq_calib_delay_v1_2.vp}
add_design {vsrc/ddr3_ip/ips2l_mcdq_cfg_apb_v1_2.vp}
add_design {vsrc/ddr3_ip/ips2l_mcdq_com_timing_v1_2.vp}
add_design {vsrc/ddr3_ip/ips2l_mcdq_dcd_bm_v1_2.vp}
add_design {vsrc/ddr3_ip/ips2l_mcdq_dcd_rowaddr_v1_2.vp}
add_design {vsrc/ddr3_ip/ips2l_mcdq_dcd_sm_v1_2.vp}
add_design {vsrc/ddr3_ip/ips2l_mcdq_dcd_top_v1_2.vp}
add_design {vsrc/ddr3_ip/ips2l_mcdq_dcp_back_ctrl_v1_2.vp}
add_design {vsrc/ddr3_ip/ips2l_mcdq_dcp_buf_v1_2.vp}
add_design {vsrc/ddr3_ip/ips2l_mcdq_dcp_out_v1_2.vp}
add_design {vsrc/ddr3_ip/ips2l_mcdq_dcp_top_v1_2.vp}
add_design {vsrc/ddr3_ip/ips2l_mcdq_dfi_v1_2.vp}
add_design {vsrc/ddr3_ip/ips2l_mcdq_lp_v1_2.vp}
add_design {vsrc/ddr3_ip/ips2l_mcdq_mrs_v1_2.vp}
add_design {vsrc/ddr3_ip/ips2l_mcdq_prefetch_fifo_v1_2.vp}
add_design {vsrc/ddr3_ip/ips2l_mcdq_rdatapath_v1_2.vp}
add_design {vsrc/ddr3_ip/ips2l_mcdq_reg_fifo2_v1_2.vp}
add_design {vsrc/ddr3_ip/ips2l_mcdq_tfaw_timing_v1_2.vp}
add_design {vsrc/ddr3_ip/ips2l_mcdq_tfaw_v1_2.vp}
add_design {vsrc/ddr3_ip/ips2l_mcdq_timing_act2wr_pass_v1_2.vp}
add_design {vsrc/ddr3_ip/ips2l_mcdq_timing_act_pass_v1_2.vp}
add_design {vsrc/ddr3_ip/ips2l_mcdq_timing_pre_pass_v1_2.vp}
add_design {vsrc/ddr3_ip/ips2l_mcdq_timing_rd_pass_v1_2.vp}
add_design {vsrc/ddr3_ip/ips2l_mcdq_timing_ref_pass_v1_2.vp}
add_design {vsrc/ddr3_ip/ips2l_mcdq_timing_wr_pass_v1_2.vp}
add_design {vsrc/ddr3_ip/ips2l_mcdq_trc_timing_v1_2.vp}
add_design {vsrc/ddr3_ip/ips2l_mcdq_ui_axi_v1_2a.vp}
add_design {vsrc/ddr3_ip/ips2l_mcdq_wdatapath_v1_2.vp}
add_design {vsrc/ddr3_ip/ips2l_mcdq_wdp_align_v1_2.vp}
add_design {vsrc/ddr3_ip/ips2l_mcdq_wdp_dcp_v1_2.vp}
add_design {vsrc/ddr3_ip/ips2l_mcdq_wrapper_v1_2b.vp}
add_design {vsrc/ddr3_ip/ips2l_rst_sync_v1_3.vp}

add_constraint {pds/sCPU.fdc}

compile -top_module soc_top -include_path {vsrc}

synthesize -ads -fanout_guide 32

dev_map
place -gplace_seed 2
route
route_optimize

report_timing
report_power

gen_netlist
gen_bit_stream
