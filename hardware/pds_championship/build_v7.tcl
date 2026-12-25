set mode "720p96_ii2_v7"
if {[info exists ::env(V7_MODE)] && $::env(V7_MODE) ne ""} { set mode $::env(V7_MODE) }

set seed 2
if {[info exists ::env(V7_SEED)] && $::env(V7_SEED) ne ""} { set seed $::env(V7_SEED) }

set clk_ns "9.500"
if {[info exists ::env(V7_CLOCK_NS)] && $::env(V7_CLOCK_NS) ne ""} { set clk_ns $::env(V7_CLOCK_NS) }

set syn_only 0
if {[info exists ::env(V7_SYN_ONLY)] && $::env(V7_SYN_ONLY) ne ""} { set syn_only $::env(V7_SYN_ONLY) }

set img_w 1280; set img_h 720; set dmax 96; set frac 6; set buf_rows 64
set use_swap 1; set use_v6_fb 1; set fb_ii2 1; set use_zncc 1; set zncc_fold 0
set use_pg 1; set use_rsched 1; set use_acc 1; set use_u5 1
set fx_int 1172; set fy_int 1172; set cx_int 640; set cy_int 360; set fb_mm 2250240
set is_board 0
# The runner projects the canonical JSON into Tcl, also saved with each snapshot.
source [file join [file dirname [info script]] production_config.tcl]
foreach {key name} {IMG_W img_w IMG_H img_h DMAX dmax FRAC frac BUF_ROWS buf_rows USE_SWAP_BUF use_swap USE_V6_FB use_v6_fb USE_ZNCC use_zncc USE_PLANE_GATE use_pg USE_REMAP_SCHED use_rsched FX_INT fx_int FY_INT fy_int CX_INT cx_int CY_INT cy_int FB_MM_Q4 fb_mm} {
    set $name $cfg($key)
}
foreach {key val} {USE_V5_FB 0 USE_PLANE_SUB 0 ENABLE_V5_CTRL 1 STRICT_C63 1 STRICT_MASK 1} {
    if {$cfg($key) != $val} {error "wrapper incompatible: $key"}
}

switch -exact -- $mode {
    "720p96_ii2_v7" {
        set fb_ii2 1; set use_acc 1; set use_u5 1
    }
    "720p96_ii1_v7" {
        set fb_ii2 0; set use_acc 1; set use_u5 1
    }
    "720p96_board_v7" {
        set is_board 1; set fb_ii2 1; set use_acc 0; set use_u5 1
    }
    default {
        puts "ERROR: Unknown V7_MODE=$mode"
        exit 2
    }
}

set out_root "D:/FPGA/.sim_out/pds_v7"
if {[info exists ::env(V7_OUT_ROOT)] && $::env(V7_OUT_ROOT) ne ""} { set out_root $::env(V7_OUT_ROOT) }

set run_tag ""
if {[info exists ::env(V7_TAG)] && $::env(V7_TAG) ne ""} { set run_tag "_$::env(V7_TAG)" }

set clk_tag [string map {. p} $clk_ns]
set run_dir "${out_root}/${mode}${run_tag}_s${seed}_${clk_tag}ns"
file mkdir $run_dir
cd $run_dir

set top_mod "v6_top_inst"
set half_ns [format "%.3f" [expr {double($clk_ns) / 2.0}]]
set gen_fdc "${run_dir}/run.fdc"
set gen_top "${run_dir}/v6_top_inst.v"

if {$is_board} {
    set f_in [open "D:/FPGA/hardware/pds_board_vga64/stereo_board_v5.fdc" r]
    set fdc_txt [read $f_in]; close $f_in
    regsub -all -- {-period \{10\.000\} -waveform \{0\.000 5\.000\}} $fdc_txt "-period {$clk_ns} -waveform {0.000 $half_ns}" fdc_txt
    set f_out [open $gen_fdc w]; puts $f_out $fdc_txt; close $f_out

    set ft [open $gen_top w]
    puts $ft "module v6_top_inst("
    puts $ft "    input wire clk, input wire rstn, input wire key,"
    puts $ft "    output wire uart_tx, input wire uart_rx, output wire \[7:0\] led,"
    puts $ft "    inout wire \[2:0\] i2c_scl, inout wire \[2:0\] i2c_sda,"
    puts $ft "    input wire cam1_pclk, input wire cam1_href, input wire cam1_vsync, input wire \[7:0\] cam1_data, output wire cam1_reset,"
    puts $ft "    input wire cam2_pclk, input wire cam2_href, input wire cam2_vsync, input wire \[7:0\] cam2_data, output wire cam2_reset"
    puts $ft ");"
    puts $ft "    stereo_board_v7 #(.IMG_W($img_w), .IMG_H($img_h), .DMAX($dmax), .FRAC($frac), .BUF_ROWS($buf_rows),"
    puts $ft "        .USE_SWAP_BUF($use_swap), .USE_V6_FB($use_v6_fb), .FB_MODE_II2($fb_ii2), .USE_ZNCC($use_zncc), .USE_PLANE_GATE($use_pg)) u_dut ("
    puts $ft "        .clk(clk), .rstn(rstn), .key(key), .uart_tx(uart_tx), .uart_rx(uart_rx), .led(led),"
    puts $ft "        .i2c_scl(i2c_scl), .i2c_sda(i2c_sda),"
    puts $ft "        .cam1_pclk(cam1_pclk), .cam1_href(cam1_href), .cam1_vsync(cam1_vsync), .cam1_data(cam1_data), .cam1_reset(cam1_reset),"
    puts $ft "        .cam2_pclk(cam2_pclk), .cam2_href(cam2_href), .cam2_vsync(cam2_vsync), .cam2_data(cam2_data), .cam2_reset(cam2_reset));"
    puts $ft "endmodule"
    close $ft
} else {
    set f_in [open "D:/FPGA/hardware/pds_championship/championship_v5.fdc" r]
    set fdc_txt [read $f_in]; close $f_in
    regsub -all -- {-period \{10\.000\} -waveform \{0\.000 5\.000\}} $fdc_txt "-period {$clk_ns} -waveform {0.000 $half_ns}" fdc_txt
    set f_out [open $gen_fdc w]; puts $f_out $fdc_txt; close $f_out

    set ft [open $gen_top w]
    puts $ft "module v6_top_inst(input wire clk, input wire rstn, input wire key, input wire uart_rx, output wire uart_tx, output wire \[7:0\] led);"
    puts $ft "    championship_v6_wrap #(.IMG_W($img_w), .IMG_H($img_h), .DMAX($dmax), .FRAC($frac), .BUF_ROWS($buf_rows),"
    puts $ft "        .USE_SWAP_BUF($use_swap), .USE_V6_FB($use_v6_fb), .FB_MODE_II2($fb_ii2),"
    puts $ft "        .USE_ZNCC($use_zncc), .ZNCC_FOLD_II2($zncc_fold), .USE_PLANE_GATE($use_pg),"
    puts $ft "        .USE_REMAP_SCHED($use_rsched), .USE_STATIC_ACCUM($use_acc), .USE_UDP_V5($use_u5),"
    puts $ft "        .FX_INT($fx_int), .FY_INT($fy_int), .CX_INT($cx_int), .CY_INT($cy_int), .FB_MM_Q4($fb_mm)) u_dut ("
    puts $ft "        .clk(clk), .rstn(rstn), .key(key), .uart_rx(uart_rx), .uart_tx(uart_tx), .led(led));"
    puts $ft "endmodule"
    close $ft
}

puts "=== PDS v7 BUILD: mode=$mode seed=$seed clk=${clk_ns}ns dir=$run_dir ==="
create_project v7_build.pds -project_type rtl -force -syn_tool ads -in_process
set_arch -family Logos2 -device PG2L200H -speedgrade -6 -package FBB676

add_design {D:/FPGA/hardware/fpga_core/grid_lut_interp.v}
add_design {D:/FPGA/hardware/fpga_core/remap_bilinear.v}
add_design {D:/FPGA/hardware/fpga_core/ad_census7_omni.v}
add_design {D:/FPGA/hardware/fpga_core/fwd_line_swap_v5.v}
add_design {D:/FPGA/hardware/fpga_core/sgm_feedback_v5.v}
add_design {D:/FPGA/hardware/fpga_core/sgm_feedback_v6.v}
add_design {D:/FPGA/hardware/fpga_core/sgm_5path_wta_fused.v}
add_design {D:/FPGA/hardware/fpga_core/log2_q16_v5.v}
add_design {D:/FPGA/hardware/fpga_core/zncc11_refine_v6.v}
add_design {D:/FPGA/hardware/fpga_core/plane_gate_v5.v}
add_design {D:/FPGA/hardware/fpga_core/hole_fill_guided.v}
add_design {D:/FPGA/hardware/fpga_core/ccl_3d_locator.v}
add_design {D:/FPGA/hardware/fpga_sys/stereo_sync_align.v}
add_design {D:/FPGA/hardware/fpga_sys/obstacle_5sector.v}
add_design {D:/FPGA/hardware/fpga_sys/crc16_ccitt.v}
add_design {D:/FPGA/hardware/fpga_sys/udp_ipg_pacer.v}
add_design {D:/FPGA/hardware/fpga_sys/udp_packet_framer.v}
add_design {D:/FPGA/hardware/fpga_sys/udp_v5_framer.v}
add_design {D:/FPGA/hardware/fpga_sys/static_pair_accum_v6.v}
add_design {D:/FPGA/hardware/fpga_sys/rect_join_v6.v}
add_design {D:/FPGA/hardware/fpga_sys/remap_scheduler_v6.v}
add_design {D:/FPGA/hardware/fpga_sys/turbo_cmap_lut.v}
add_design {D:/FPGA/hardware/fpga_sys/hdmi_hud_quad.v}
add_design {D:/FPGA/hardware/fpga_sys/stereo_vision_top.v}

if {$is_board} {
    add_design {D:/FPGA/hardware/pds_board_vga64/live_uart_dual/rtl/i2c_master.v}
    add_design {D:/FPGA/hardware/pds_board_vga64/live_uart_dual/rtl/ov5640_init_rom_v4.v}
    add_design {D:/FPGA/hardware/pds_board_vga64/live_uart_dual/rtl/ov5640_dual_init_sync.v}
    add_design {D:/FPGA/hardware/pds_board_vga64/rtl/dvp_async_v6.v}
    add_design {D:/FPGA/hardware/fpga_sys/vts_servo_v7.v}
    add_design {D:/FPGA/hardware/fpga_sys/pair_ingress_v7.v}
    add_design {D:/FPGA/hardware/fpga_sys/pair_timestamp_v6.v}
    add_design {D:/FPGA/hardware/fpga_sys/row_sender_v7.v}
    add_design {D:/FPGA/hardware/pds_board_vga64/rtl/stereo_board_v7.v}
} else {
    add_design {D:/FPGA/hardware/pds_championship/championship_v6_wrap.v}
}
add_design $gen_top
add_constraint $gen_fdc

compile -top_module $top_mod
synthesize -ads -fanout_guide 32
if {!$syn_only} {
    dev_map
    place -gplace_seed $seed
    route
    route_optimize
    report_timing
}
puts "=== PDS v7 BUILD DONE: mode=$mode seed=$seed clk=${clk_ns}ns ==="
