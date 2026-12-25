create_project audit.pds -project_type rtl -force -syn_tool ads -in_process
set_arch -family Logos2 -device PG2L200H -speedgrade -6 -package FBB676

add_design {D:/FPGA/hardware/fpga_core/grid_lut_interp.v}
add_design {D:/FPGA/hardware/fpga_core/remap_bilinear.v}
add_design {D:/FPGA/hardware/fpga_core/ad_census7_omni.v}
add_design {D:/FPGA/.sim_out/v4_audit/candidate.v}
add_design {D:/FPGA/hardware/fpga_core/hole_fill_guided.v}
add_design {D:/FPGA/hardware/fpga_core/ccl_3d_locator.v}
add_design {D:/FPGA/hardware/fpga_sys/stereo_sync_align.v}
add_design {D:/FPGA/hardware/fpga_sys/obstacle_5sector.v}
add_design {D:/FPGA/hardware/fpga_sys/crc16_ccitt.v}
add_design {D:/FPGA/hardware/fpga_sys/udp_ipg_pacer.v}
add_design {D:/FPGA/hardware/fpga_sys/udp_packet_framer.v}
add_design {D:/FPGA/hardware/fpga_sys/turbo_cmap_lut.v}
add_design {D:/FPGA/hardware/fpga_sys/hdmi_hud_quad.v}
add_design {D:/FPGA/hardware/fpga_sys/stereo_vision_top.v}
add_design {D:/FPGA/hardware/pds_championship/championship_synth_wrap.v}

add_constraint {D:/FPGA/hardware/pds_championship/championship_synth.fdc}

compile -top_module championship_synth_wrap
synthesize -ads -fanout_guide 32
exit
