// E98 digital camera replay. RX datagrams enter the actual grid commit logic.
// One expected CRC per executable. No PHY, physical clock crossings or DDR model.
module tb_grid_replay #(parameter [31:0] CHECKSUM=0)(
    input wire clk, rst, launch, permit, sof, eol,
    input wire rx, start_packet, end_packet, input wire [7:0] payload,
    output wire grid_fault, installed, acknowledge,
    input wire [7:0] raw_l, raw_r, input wire [31:0] current_id,
    output wire fire, output wire [31:0] admitted, done, drops, ofid,
    output wire send, first, last, fault, loc_bad,
    output wire [3:0] join_errors, output wire [39:0] result
);
    `include "depth_profile.vh"
    wire ready, v, s, e;
    wire [7:0] l,r,confidence;
    wire [15:0] q;
    wire [55:0] data;
    reg [31:0] tick;
    always @(posedge clk) if(rst) tick<=0; else tick<=tick+1'b1;
    assign fire=permit && ready;
    stereo_vision_top #(.IMG_W(V9_IMG_W),.IMG_H(V9_IMG_H),.DMAX(V9_DMAX),.BUF_ROWS(V9_BUF_ROWS),
        .CLK_HZ(27000000),.FRAC(V9_FRAC),.FX_INT(V9_FX_INT),.FY_INT(V9_FY_INT),
        .CX_INT(V9_CX_INT),.CY_INT(V9_CY_INT),.FB_MM_Q4(V9_FB_MM_Q4),
        .ENABLE_V5_CTRL(1),.STRICT_MASK(1),.STRICT_C63(1),
        .WATCHDOG_CYCLES(54000),.FRAME_DEADLINE_CYC(1500000),
        .USE_REMAP_SCHED(1),.LOOKAHEAD_Y(V9_LOOKAHEAD_Y),.LOOKBACK_Y(V9_LOOKBACK_Y),
        .GRID_VERIFY_V9(1),.GRID_CRC32_V9(CHECKSUM),.GRID_ID_V9(V9_CALIB_ID),
        .GRID_EPOCH_V9(V9_CFG_EPOCH),.USE_PLANE_SUB(0),.USE_SWAP_BUF(1),
        .USE_V6_FB(1),.FB_MODE_II2(0),.USE_ZNCC(1),.RJ_FIFO_AW(14)) vision(
        .clk(clk),.rst_n(~rst),.cfg_bypass_remap(1'b0),
        .cam1_vsync(1'b0),.cam1_href(1'b0),.cam2_vsync(1'b0),.cam2_href(1'b0),
        .cam_in_valid(fire),.cam_in_sof(sof),.cam_in_eol(eol),.cam_left_raw(raw_l),.cam_right_raw(raw_r),
        .cfg_warn_q4(16'd640),.cfg_danger_q4(16'd1280),.cfg_min_hits(16'd8),
        .cfg_ccl_d_min(16'd64),.cfg_ccl_d_max(16'd6080),.cfg_ccl_min_area(16'd16),
        .cfg_ccl_iir_en(1'b0),.cfg_ipg_cycles(16'd0),
        .in_frame_id(current_id),.in_cfg_epoch(V9_CFG_EPOCH),.in_calib_id(V9_CALIB_ID),.in_timestamp(tick),
        .in_plane_en(1'b0),.in_plane_a_q16(24'sd0),.in_plane_b_q16(24'sd0),.in_plane_c_q16(32'sd0),
        .in_plane_margin_q4(16'd0),.in_out_ready(1'b1),.in_pair_cancel(1'b0),
        .udp_rx_valid(rx),.udp_rx_sop(start_packet),.udp_rx_eop(end_packet),.udp_rx_byte(payload),
        .udp_lut_ack_req(acknowledge),.grid_installed_v9(installed),.grid_fault_v9(grid_fault),
        .udp_tx_req(1'b0),.pix_ready(ready),.out_frame_id(ofid),
        .stat_admit_cnt(admitted),.stat_drop_cnt(drops),.stat_done_cnt(done),
        .loc_frame_error(loc_bad),.out_ref_valid(v),.out_ref_sof(s),.out_ref_eol(e),.out_ref_disp_q6(q),
        .out_ref_luma(l),.out_ref_right_luma(r),.out_ref_conf(confidence),.rj_err_flags(join_errors));

    axial_support_v11 #(.W(V9_IMG_W),.H(V9_IMG_H)) support(
        clk,rst,launch,1'b0,1'b0,v,s,e,{confidence,q,r,l,16'b0},
        send,first,last,data,fault);
    assign result=data[55:16];
endmodule
