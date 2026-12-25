`timescale 1ns/1ps
// =============================================================================
// tb_prod_chain_v61.sv — OmniStereo-PG200 v6.1 Full Production Chain Verification (P0.1)
//
// Eliminates ALL v6 tb_prod_join_v6 blind spots (NO cfg_bypass_remap=1, NO USE_REMAP_SCHED=0!):
//   - DUT A (64x24, D32, Q6, USE_REMAP_SCHED=1, cfg_bypass_remap=0, LOOKAHEAD_Y=3, II=2):
//       T1: Identity LUT (0,0) + random input bubbles + random in_out_ready backpressure + mid-frame cfg mutation
//       T2: Subpixel LUT (+0.5,+0.5) bit-exact vs Python rtl_prod_golden_v61
//       T3: Non-zero vertical offset LUT (L:-0.25,+1.5; R:+0.25,+1.5) bit-exact vs Python
//       T4: Short-row + truncated-frame Watchdog synchronous flush + generation_id++ + clean T1 re-run (0 residual!)
//   - DUT B1 (144x24, REAL D96, Q6, USE_REMAP_SCHED=1, cfg_bypass_remap=0, II=2):
//       T5: Real D96 foreground d=68 + subpixel LUT bit-exact vs Python (3456/3456 px, 0 err)
//   - DUT B2 (144x24, REAL D96, Q6, USE_REMAP_SCHED=1, cfg_bypass_remap=0, II=1):
//       T6: Real D96 II=1 vs II=2 vs Python bit-exact 0-err equivalence + exact cycle throughput measurement!
// =============================================================================
module tb_prod_chain_v61;
    reg clk = 1'b0;
    always #5 clk = ~clk;

    // =========================================================================
    // DUT A: 64x24 D32 Q6, USE_REMAP_SCHED=1, cfg_bypass_remap=0, LOOKAHEAD_Y=3, II=2
    // =========================================================================
    localparam integer WA = 64, HA = 24, DA = 32, NA = WA * HA;
    localparam integer GWA = (WA + 15) / 16 + 1;
    localparam integer GHA = (HA + 15) / 16 + 1;

    reg        a_rst_n = 1'b0;
    reg        a_cv = 0, a_csof = 0, a_ceol = 0, a_outrdy = 1'b1;
    reg [7:0]  a_cl = 0, a_cr = 0;
    reg [31:0] a_fid = 1, a_cal = 32'h0610_A001;
    reg [15:0] a_ep = 16'd1;
    reg [63:0] a_ts = 64'd1000;
    reg        a_pen = 1'b1;
    reg signed [23:0] a_pa = 24'sd0, a_pb = 24'sd0;
    reg signed [31:0] a_pc = 32'sd320 <<< 16;
    reg [15:0] a_pm = 16'd64;

    wire        a_frdy, a_fval, a_prdy, a_rv, a_rsof, a_reol, a_rdid, a_pgfg;
    wire        a_locv, a_loccd, a_locfe, a_locrv, a_obsv;
    wire [31:0] a_ofid, a_ocal, a_sadm, a_sdon, a_sdrp;
    wire [15:0] a_oep, a_ogen, a_rjpk, a_rdisp;
    wire [63:0] a_ots;
    wire [7:0]  a_rlum, a_rconf;
    wire [3:0]  a_sdr, a_rjerr, a_locov;
    wire signed [31:0] a_locz;

    stereo_vision_top #(
        .IMG_W(WA), .IMG_H(HA), .DMAX(DA), .BUF_ROWS(16),
        .FX_INT(1172), .FY_INT(1172), .CX_INT(32), .CY_INT(12), .FB_MM_Q4(2250240),
        .USE_PLANE_SUB(0), .STRICT_MASK(1), .ENABLE_V5_CTRL(1),
        .WATCHDOG_CYCLES(1500), .FRAC(6),
        .USE_SWAP_BUF(1), .USE_V5_FB(0), .USE_V6_FB(1), .FB_MODE_II2(1),
        .USE_ZNCC(1), .ZNCC_FOLD_II2(0), .USE_PLANE_GATE(1),
        .STRICT_C63(1), .USE_REMAP_SCHED(1), .LOOKAHEAD_Y(3), .LOOKBACK_Y(1), .RJ_FIFO_AW(11)
    ) dut_a (
        .clk(clk), .rst_n(a_rst_n),
        .cam1_vsync(1'b0), .cam1_href(1'b0), .cam2_vsync(1'b0), .cam2_href(1'b0),
        .cam_in_valid(a_cv), .cam_in_sof(a_csof), .cam_in_eol(a_ceol),
        .cam_left_raw(a_cl), .cam_right_raw(a_cr),
        .remap_scan_valid(1'b0), .remap_scan_sof(1'b0), .remap_scan_eol(1'b0),
        .cfg_bypass_remap(1'b0),
        .cfg_warn_q4(16'd640), .cfg_danger_q4(16'd1280), .cfg_min_hits(16'd8),
        .cfg_ccl_d_min(16'd192), .cfg_ccl_d_max(16'd6144),
        .cfg_ccl_min_area(16'd16), .cfg_ccl_iir_en(1'b0), .cfg_ipg_cycles(16'd4),
        .in_frame_id(a_fid), .in_cfg_epoch(a_ep), .in_calib_id(a_cal), .in_timestamp(a_ts),
        .in_plane_en(a_pen), .in_plane_a_q16(a_pa), .in_plane_b_q16(a_pb),
        .in_plane_c_q16(a_pc), .in_plane_margin_q4(a_pm), .in_out_ready(a_outrdy),
        .frame_ready(a_frdy), .frame_valid(a_fval),
        .out_frame_id(a_ofid), .out_cfg_epoch(a_oep), .out_calib_id(a_ocal), .out_timestamp(a_ots),
        .stat_admit_cnt(a_sadm), .stat_done_cnt(a_sdon), .stat_drop_cnt(a_sdrp), .stat_drop_reason(a_sdr),
        .obs_valid(a_obsv),
        .loc_valid(a_locv), .loc_obj_valid(a_locov), .loc_z_mm(a_locz),
        .hdmi_in_de(1'b0), .hdmi_in_x(12'd0), .hdmi_in_y(12'd0),
        .hdmi_in_left(8'd0), .hdmi_in_right(8'd0), .hdmi_in_disp_q4(16'hFFFF),
        .udp_tx_req(1'b0), .udp_tx_msg_type(8'd0), .udp_tx_frame_id(8'd0),
        .udp_tx_row_id(16'd0), .udp_tx_plen(16'd0), .udp_tx_pay_byte(8'd0),
        .udp_rx_valid(1'b0), .udp_rx_sop(1'b0), .udp_rx_eop(1'b0), .udp_rx_byte(8'd0),
        .pix_ready(a_prdy), .rj_stat_peak(a_rjpk), .rj_err_flags(a_rjerr),
        .loc_ccl_done(a_loccd), .loc_frame_error(a_locfe), .loc_result_valid(a_locrv),
        .out_generation_id(a_ogen),
        .out_ref_valid(a_rv), .out_ref_sof(a_rsof), .out_ref_eol(a_reol),
        .out_ref_disp_q6(a_rdisp), .out_ref_luma(a_rlum), .out_ref_conf(a_rconf),
        .out_ref_refined(a_rdid), .out_pg_fg_valid(a_pgfg)
    );

    // =========================================================================
    // DUT B1 (II=2) & DUT B2 (II=1): REAL D96 (144x24), USE_REMAP_SCHED=1, cfg_bypass_remap=0
    // =========================================================================
    localparam integer WB = 144, HB = 24, DB = 96, NB = WB * HB;
    localparam integer GWB = (WB + 15) / 16 + 1;
    localparam integer GHB = (HB + 15) / 16 + 1;

    reg        b_rst_n = 1'b0;
    reg        b1_cv = 0, b1_csof = 0, b1_ceol = 0;
    reg [7:0]  b1_cl = 0, b1_cr = 0;
    reg        b2_cv = 0, b2_csof = 0, b2_ceol = 0;
    reg [7:0]  b2_cl = 0, b2_cr = 0;

    wire        b1_frdy, b1_prdy, b1_rv, b1_rdid, b1_locv, b1_locrv;
    wire [15:0] b1_rjpk, b1_rdisp;
    wire [7:0]  b1_rlum, b1_rconf;
    wire [3:0]  b1_rjerr;
    wire        b2_frdy, b2_prdy, b2_rv, b2_rdid, b2_locv, b2_locrv;
    wire [15:0] b2_rjpk, b2_rdisp;
    wire [7:0]  b2_rlum, b2_rconf;
    wire [3:0]  b2_rjerr;

    stereo_vision_top #(
        .IMG_W(WB), .IMG_H(HB), .DMAX(DB), .BUF_ROWS(16),
        .FX_INT(1172), .FY_INT(1172), .CX_INT(72), .CY_INT(12), .FB_MM_Q4(2250240),
        .USE_PLANE_SUB(0), .STRICT_MASK(1), .ENABLE_V5_CTRL(1),
        .WATCHDOG_CYCLES(4000), .FRAC(6),
        .USE_SWAP_BUF(1), .USE_V5_FB(0), .USE_V6_FB(1), .FB_MODE_II2(1),
        .USE_ZNCC(1), .ZNCC_FOLD_II2(0), .USE_PLANE_GATE(1),
        .STRICT_C63(1), .USE_REMAP_SCHED(1), .LOOKAHEAD_Y(2), .LOOKBACK_Y(1), .RJ_FIFO_AW(12)
    ) dut_b1_ii2 (
        .clk(clk), .rst_n(b_rst_n),
        .cam1_vsync(1'b0), .cam1_href(1'b0), .cam2_vsync(1'b0), .cam2_href(1'b0),
        .cam_in_valid(b1_cv), .cam_in_sof(b1_csof), .cam_in_eol(b1_ceol),
        .cam_left_raw(b1_cl), .cam_right_raw(b1_cr),
        .remap_scan_valid(1'b0), .remap_scan_sof(1'b0), .remap_scan_eol(1'b0),
        .cfg_bypass_remap(1'b0),
        .cfg_warn_q4(16'd1280), .cfg_danger_q4(16'd2560), .cfg_min_hits(16'd16),
        .cfg_ccl_d_min(16'd192), .cfg_ccl_d_max(16'd6144),
        .cfg_ccl_min_area(16'd16), .cfg_ccl_iir_en(1'b0), .cfg_ipg_cycles(16'd4),
        .in_frame_id(32'd101), .in_cfg_epoch(16'd11), .in_calib_id(32'h0610_B001), .in_timestamp(64'd9000),
        .in_plane_en(1'b1), .in_plane_a_q16(24'sd0), .in_plane_b_q16(24'sd0),
        .in_plane_c_q16(32'sd1280 <<< 16), .in_plane_margin_q4(16'd128), .in_out_ready(1'b1),
        .frame_ready(b1_frdy),
        .loc_valid(b1_locv),
        .hdmi_in_de(1'b0), .hdmi_in_x(12'd0), .hdmi_in_y(12'd0),
        .hdmi_in_left(8'd0), .hdmi_in_right(8'd0), .hdmi_in_disp_q4(16'hFFFF),
        .udp_tx_req(1'b0), .udp_tx_msg_type(8'd0), .udp_tx_frame_id(8'd0),
        .udp_tx_row_id(16'd0), .udp_tx_plen(16'd0), .udp_tx_pay_byte(8'd0),
        .udp_rx_valid(1'b0), .udp_rx_sop(1'b0), .udp_rx_eop(1'b0), .udp_rx_byte(8'd0),
        .pix_ready(b1_prdy), .rj_stat_peak(b1_rjpk), .rj_err_flags(b1_rjerr),
        .loc_result_valid(b1_locrv),
        .out_ref_valid(b1_rv), .out_ref_disp_q6(b1_rdisp),
        .out_ref_luma(b1_rlum), .out_ref_conf(b1_rconf), .out_ref_refined(b1_rdid)
    );

    stereo_vision_top #(
        .IMG_W(WB), .IMG_H(HB), .DMAX(DB), .BUF_ROWS(16),
        .FX_INT(1172), .FY_INT(1172), .CX_INT(72), .CY_INT(12), .FB_MM_Q4(2250240),
        .USE_PLANE_SUB(0), .STRICT_MASK(1), .ENABLE_V5_CTRL(1),
        .WATCHDOG_CYCLES(4000), .FRAC(6),
        .USE_SWAP_BUF(1), .USE_V5_FB(0), .USE_V6_FB(1), .FB_MODE_II2(0),
        .USE_ZNCC(1), .ZNCC_FOLD_II2(0), .USE_PLANE_GATE(1),
        .STRICT_C63(1), .USE_REMAP_SCHED(1), .LOOKAHEAD_Y(2), .LOOKBACK_Y(1), .RJ_FIFO_AW(12)
    ) dut_b2_ii1 (
        .clk(clk), .rst_n(b_rst_n),
        .cam1_vsync(1'b0), .cam1_href(1'b0), .cam2_vsync(1'b0), .cam2_href(1'b0),
        .cam_in_valid(b2_cv), .cam_in_sof(b2_csof), .cam_in_eol(b2_ceol),
        .cam_left_raw(b2_cl), .cam_right_raw(b2_cr),
        .remap_scan_valid(1'b0), .remap_scan_sof(1'b0), .remap_scan_eol(1'b0),
        .cfg_bypass_remap(1'b0),
        .cfg_warn_q4(16'd1280), .cfg_danger_q4(16'd2560), .cfg_min_hits(16'd16),
        .cfg_ccl_d_min(16'd192), .cfg_ccl_d_max(16'd6144),
        .cfg_ccl_min_area(16'd16), .cfg_ccl_iir_en(1'b0), .cfg_ipg_cycles(16'd4),
        .in_frame_id(32'd102), .in_cfg_epoch(16'd12), .in_calib_id(32'h0610_B002), .in_timestamp(64'd9100),
        .in_plane_en(1'b1), .in_plane_a_q16(24'sd0), .in_plane_b_q16(24'sd0),
        .in_plane_c_q16(32'sd1280 <<< 16), .in_plane_margin_q4(16'd128), .in_out_ready(1'b1),
        .frame_ready(b2_frdy),
        .loc_valid(b2_locv),
        .hdmi_in_de(1'b0), .hdmi_in_x(12'd0), .hdmi_in_y(12'd0),
        .hdmi_in_left(8'd0), .hdmi_in_right(8'd0), .hdmi_in_disp_q4(16'hFFFF),
        .udp_tx_req(1'b0), .udp_tx_msg_type(8'd0), .udp_tx_frame_id(8'd0),
        .udp_tx_row_id(16'd0), .udp_tx_plen(16'd0), .udp_tx_pay_byte(8'd0),
        .udp_rx_valid(1'b0), .udp_rx_sop(1'b0), .udp_rx_eop(1'b0), .udp_rx_byte(8'd0),
        .pix_ready(b2_prdy), .rj_stat_peak(b2_rjpk), .rj_err_flags(b2_rjerr),
        .loc_result_valid(b2_locrv),
        .out_ref_valid(b2_rv), .out_ref_disp_q6(b2_rdisp),
        .out_ref_luma(b2_rlum), .out_ref_conf(b2_rconf), .out_ref_refined(b2_rdid)
    );

    // Vector memories
    reg [7:0]  va_rl [0:NA-1], va_rr [0:NA-1], va_gl [0:NA-1], va_gc [0:NA-1];
    reg [15:0] va_gq [0:NA-1];
    reg [63:0] va_lut [0:GWA*GHA-1];

    reg [7:0]  vb_rl [0:NB-1], vb_rr [0:NB-1], vb_gl [0:NB-1], vb_gc [0:NB-1];
    reg [15:0] vb_gq [0:NB-1];
    reg [63:0] vb_lut [0:GWB*GHB-1];

    integer fail_cnt = 0;

    // Helper: direct preload of LUT BRAMs inside DUT A (matches grid_lut_interp bank organization)
    task automatic load_lut_a;
        integer gy, gx, idx, bnk, adr;
        reg [63:0] w64;
        begin
            for (gy = 0; gy < GHA; gy = gy + 1) begin
                for (gx = 0; gx < GWA; gx = gx + 1) begin
                    idx = gy * GWA + gx;
                    w64 = va_lut[idx];
                    bnk = (gy & 1) * 2 + (gx & 1);
                    adr = (gy >> 1) * ((GWA + 1) / 2) + (gx >> 1);
                    case (bnk)
                        0: begin dut_a.u_lut_l.lut_b00[adr] = w64[31:0]; dut_a.u_lut_r.lut_b00[adr] = w64[63:32]; end
                        1: begin dut_a.u_lut_l.lut_b01[adr] = w64[31:0]; dut_a.u_lut_r.lut_b01[adr] = w64[63:32]; end
                        2: begin dut_a.u_lut_l.lut_b10[adr] = w64[31:0]; dut_a.u_lut_r.lut_b10[adr] = w64[63:32]; end
                        3: begin dut_a.u_lut_l.lut_b11[adr] = w64[31:0]; dut_a.u_lut_r.lut_b11[adr] = w64[63:32]; end
                    endcase
                end
            end
        end
    endtask

    task automatic load_lut_b;
        integer gy, gx, idx, bnk, adr;
        reg [63:0] w64;
        begin
            for (gy = 0; gy < GHB; gy = gy + 1) begin
                for (gx = 0; gx < GWB; gx = gx + 1) begin
                    idx = gy * GWB + gx;
                    w64 = vb_lut[idx];
                    bnk = (gy & 1) * 2 + (gx & 1);
                    adr = (gy >> 1) * ((GWB + 1) / 2) + (gx >> 1);
                    case (bnk)
                        0: begin
                            dut_b1_ii2.u_lut_l.lut_b00[adr] = w64[31:0]; dut_b1_ii2.u_lut_r.lut_b00[adr] = w64[63:32];
                            dut_b2_ii1.u_lut_l.lut_b00[adr] = w64[31:0]; dut_b2_ii1.u_lut_r.lut_b00[adr] = w64[63:32];
                        end
                        1: begin
                            dut_b1_ii2.u_lut_l.lut_b01[adr] = w64[31:0]; dut_b1_ii2.u_lut_r.lut_b01[adr] = w64[63:32];
                            dut_b2_ii1.u_lut_l.lut_b01[adr] = w64[31:0]; dut_b2_ii1.u_lut_r.lut_b01[adr] = w64[63:32];
                        end
                        2: begin
                            dut_b1_ii2.u_lut_l.lut_b10[adr] = w64[31:0]; dut_b1_ii2.u_lut_r.lut_b10[adr] = w64[63:32];
                            dut_b2_ii1.u_lut_l.lut_b10[adr] = w64[31:0]; dut_b2_ii1.u_lut_r.lut_b10[adr] = w64[63:32];
                        end
                        3: begin
                            dut_b1_ii2.u_lut_l.lut_b11[adr] = w64[31:0]; dut_b1_ii2.u_lut_r.lut_b11[adr] = w64[63:32];
                            dut_b2_ii1.u_lut_l.lut_b11[adr] = w64[31:0]; dut_b2_ii1.u_lut_r.lut_b11[adr] = w64[63:32];
                        end
                    endcase
                end
            end
        end
    endtask

    // Run 1 full frame on DUT A with USE_REMAP_SCHED=1, cfg_bypass_remap=0, random bubbles + random in_out_ready!
    task automatic run_a_case(
        input [8*16-1:0] label,
        input integer fid_val,
        input integer ep_val,
        input integer do_backpressure
    );
        integer x, y, idx, rx, de, le, ce, zc, cyc, saw_loc, saw_obs, sent, l_ok_err;
        integer fid_err, ep_err;
        begin
            rx = 0; de = 0; le = 0; ce = 0; zc = 0; saw_loc = 0; saw_obs = 0; fid_err = 0; ep_err = 0;
            a_fid = fid_val; a_ep = ep_val[15:0]; a_cal = 32'h0610_A000 + fid_val;
            a_pc  = 32'sd320 <<< 16; a_pm = 16'd64; a_pen = 1'b1; a_outrdy = 1'b1;

            @(negedge clk);
            cyc = 0;
            while (!a_frdy && cyc < 5000) begin @(negedge clk); cyc = cyc + 1; end

            idx = 0;
            while (idx < NA) begin
                x = idx % WA;
                y = idx / WA;
                // Deterministic input bubble on every 11th cycle & random in_out_ready backpressure (cyc-driven, never deadlocks!)
                a_outrdy = do_backpressure ? (((cyc % 9) != 4) && ((cyc % 13) != 7)) : 1'b1;
                if (idx == 40) begin
                    // Mid-frame cfg mutation -> MUST NOT tear latched frame_id/cfg_epoch or plane params!
                    a_ep = ep_val[15:0] + 16'd77;
                    a_pc = 32'sd999 <<< 16;
                end
                if (a_prdy && ((idx % 11) != 3 || cyc % 2 == 0)) begin
                    a_cv   = 1'b1;
                    a_csof = (idx == 0);
                    a_ceol = (x == WA - 1);
                    a_cl   = va_rl[idx];
                    a_cr   = va_rr[idx];
                    sent   = 1;
                end else begin
                    a_cv   = 1'b0; a_csof = 1'b0; a_ceol = 1'b0;
                    sent   = 0;
                end
                @(posedge clk); #1;
                if (a_rv) begin
                    if (a_rdisp !== va_gq[rx]) begin
                        if (de < 5) $display("  [%0s DISP MIS] px=%0d got=%04x exp=%04x", label, rx, a_rdisp, va_gq[rx]);
                        de = de + 1;
                    end
                    if (a_rlum !== va_gl[rx]) begin
                        if (le < 5) $display("  [%0s LUMA MIS] px=%0d got=%02x exp=%02x", label, rx, a_rlum, va_gl[rx]);
                        le = le + 1;
                    end
                    if (a_rconf !== va_gc[rx]) begin
                        if (ce < 5) $display("  [%0s CONF MIS] px=%0d got=%02x exp=%02x", label, rx, a_rconf, va_gc[rx]);
                        ce = ce + 1;
                    end
                    if (a_ofid !== fid_val) fid_err = fid_err + 1;
                    if (a_oep  !== ep_val[15:0]) ep_err = ep_err + 1;
                    if (a_rdid) zc = zc + 1;
                    rx = rx + 1;
                end
                if (a_locv) saw_loc = 1;
                if (a_obsv) saw_obs = 1;
                @(negedge clk);
                cyc = cyc + 1;
                if (sent) idx = idx + 1;
            end

            // Drain remainder with occasional backpressure toggle
            a_cv = 1'b0; a_csof = 1'b0; a_ceol = 1'b0;
            for (cyc = 0; cyc < 12000 && (!saw_loc || !saw_obs || rx < NA || !a_frdy); cyc = cyc + 1) begin
                a_outrdy = (do_backpressure && (cyc < 2000)) ? ((cyc % 7) != 2) : 1'b1;
                @(posedge clk); #1;
                if (a_rv) begin
                    if (a_rdisp !== va_gq[rx]) begin
                        if (de < 5) $display("  [%0s DISP MIS] px=%0d got=%04x exp=%04x", label, rx, a_rdisp, va_gq[rx]);
                        de = de + 1;
                    end
                    if (a_rlum !== va_gl[rx]) le = le + 1;
                    if (a_rconf !== va_gc[rx]) ce = ce + 1;
                    if (a_ofid !== fid_val) fid_err = fid_err + 1;
                    if (a_oep  !== ep_val[15:0]) ep_err = ep_err + 1;
                    if (a_rdid) zc = zc + 1;
                    rx = rx + 1;
                end
                if (a_locv) saw_loc = 1;
                if (a_obsv) saw_obs = 1;
                @(negedge clk);
            end
            a_outrdy = 1'b1;

            $display("[%0s] rx=%0d/%0d disp_err=%0d luma_err=%0d conf_err=%0d fid_err=%0d ep_err=%0d zncc=%0d rj_pk=%0d rj_err=%b loc=%0d/%0d obs=%0d",
                     label, rx, NA, de, le, ce, fid_err, ep_err, zc, a_rjpk, a_rjerr, saw_loc, a_locrv, saw_obs);
            if (rx != NA || de != 0 || le != 0 || ce != 0 || fid_err != 0 || ep_err != 0 ||
                zc == 0 || a_rjerr != 4'd0 || !saw_loc || !saw_obs)
                fail_cnt = fail_cnt + 1;
        end
    endtask

    integer cyc1, cyc2, rx1, rx2, de1, de2, le1, le2, ce1, ce2, eq_err, zc1, zc2;
    integer idx1, idx2, sent1, sent2, loc1, loc2, gen_b, k, xw;
    reg [15:0] cap_b1 [0:NB-1];
    reg [15:0] cap_b2 [0:NB-1];

    initial begin
        a_rst_n = 0; b_rst_n = 0;
        repeat(6) @(posedge clk);
        a_rst_n = 1; b_rst_n = 1;
        repeat(2) @(posedge clk);

        // ---- T1: D32 Identity LUT + random bubbles + random in_out_ready + mid-frame cfg mutation ----
        $readmemh(".sim_out/v61/prod_vec/d32_ident_raw_l.hex",    va_rl);
        $readmemh(".sim_out/v61/prod_vec/d32_ident_raw_r.hex",    va_rr);
        $readmemh(".sim_out/v61/prod_vec/d32_ident_rect_l.hex",   va_gl);
        $readmemh(".sim_out/v61/prod_vec/d32_ident_ref_q6.hex",   va_gq);
        $readmemh(".sim_out/v61/prod_vec/d32_ident_ref_conf.hex", va_gc);
        $readmemh(".sim_out/v61/prod_vec/d32_ident_lut.hex",      va_lut);
        load_lut_a();
        run_a_case("T1_D32_IDENT_BP", 11, 1, 1);

        // ---- T2: D32 Subpixel LUT (+0.5,+0.5) ----
        $readmemh(".sim_out/v61/prod_vec/d32_subpix_raw_l.hex",    va_rl);
        $readmemh(".sim_out/v61/prod_vec/d32_subpix_raw_r.hex",    va_rr);
        $readmemh(".sim_out/v61/prod_vec/d32_subpix_rect_l.hex",   va_gl);
        $readmemh(".sim_out/v61/prod_vec/d32_subpix_ref_q6.hex",   va_gq);
        $readmemh(".sim_out/v61/prod_vec/d32_subpix_ref_conf.hex", va_gc);
        $readmemh(".sim_out/v61/prod_vec/d32_subpix_lut.hex",      va_lut);
        load_lut_a();
        run_a_case("T2_D32_SUBPIX", 12, 2, 0);

        // ---- T3: D32 Non-zero vertical offset LUT (dy=+1.5, L/R diff dx) ----
        $readmemh(".sim_out/v61/prod_vec/d32_voff_raw_l.hex",    va_rl);
        $readmemh(".sim_out/v61/prod_vec/d32_voff_raw_r.hex",    va_rr);
        $readmemh(".sim_out/v61/prod_vec/d32_voff_rect_l.hex",   va_gl);
        $readmemh(".sim_out/v61/prod_vec/d32_voff_ref_q6.hex",   va_gq);
        $readmemh(".sim_out/v61/prod_vec/d32_voff_ref_conf.hex", va_gc);
        $readmemh(".sim_out/v61/prod_vec/d32_voff_lut.hex",      va_lut);
        load_lut_a();
        run_a_case("T3_D32_VOFF15", 13, 3, 1);

        // ---- T4: Short-row + truncated frame -> Watchdog flush -> clean recovery ----
        $readmemh(".sim_out/v61/prod_vec/d32_ident_raw_l.hex",    va_rl);
        $readmemh(".sim_out/v61/prod_vec/d32_ident_raw_r.hex",    va_rr);
        $readmemh(".sim_out/v61/prod_vec/d32_ident_rect_l.hex",   va_gl);
        $readmemh(".sim_out/v61/prod_vec/d32_ident_ref_q6.hex",   va_gq);
        $readmemh(".sim_out/v61/prod_vec/d32_ident_ref_conf.hex", va_gc);
        $readmemh(".sim_out/v61/prod_vec/d32_ident_lut.hex",      va_lut);
        load_lut_a();
        gen_b = a_ogen;
        @(negedge clk);
        a_fid = 99; a_ep = 99;
        // Send 5 rows (row 0..3 full, row 4 short 10px with early EOL) then stop -> forces remap SOF + WD expiry!
        for (xw = 0; xw < WA * 4 + 10; xw = xw + 1) begin
            a_cv   = 1'b1;
            a_csof = (xw == 0);
            a_ceol = ((xw % WA) == (WA - 1)) || (xw == WA * 4 + 9);
            a_cl   = va_rl[xw];
            a_cr   = va_rr[xw];
            @(posedge clk); @(negedge clk);
        end
        a_cv = 1'b0; a_csof = 1'b0; a_ceol = 1'b0;
        for (k = 0; k < 3000 && (a_ogen == gen_b); k = k + 1) @(posedge clk);
        repeat(10) @(posedge clk);
        $display("[T4_WD_REMAP] gen=%0d->%0d frdy=%0d drop=%0d reason=%b", gen_b, a_ogen, a_frdy, a_sdrp, a_sdr);
        if (a_ogen != gen_b + 1 || !a_frdy || !a_sdr[3]) fail_cnt = fail_cnt + 1;
        // Re-run T1 after watchdog flush to prove ZERO residual FIFO/LUT/pipeline contamination!
        run_a_case("T4_POST_WD_REC", 14, 4, 0);

        // ---- T5 & T6: REAL D96 (144x24, fg d=68) USE_REMAP_SCHED=1, cfg_bypass_remap=0, II=2 vs II=1 ----
        $readmemh(".sim_out/v61/prod_vec/d96_subpix_raw_l.hex",    vb_rl);
        $readmemh(".sim_out/v61/prod_vec/d96_subpix_raw_r.hex",    vb_rr);
        $readmemh(".sim_out/v61/prod_vec/d96_subpix_rect_l.hex",   vb_gl);
        $readmemh(".sim_out/v61/prod_vec/d96_subpix_ref_q6.hex",   vb_gq);
        $readmemh(".sim_out/v61/prod_vec/d96_subpix_ref_conf.hex", vb_gc);
        $readmemh(".sim_out/v61/prod_vec/d96_subpix_lut.hex",      vb_lut);
        load_lut_b();

        idx1 = 0; idx2 = 0; rx1 = 0; rx2 = 0; de1 = 0; de2 = 0; le1 = 0; le2 = 0; ce1 = 0; ce2 = 0;
        zc1 = 0; zc2 = 0; loc1 = 0; loc2 = 0; cyc1 = 0; cyc2 = 0;
        @(negedge clk);
        for (k = 0; k < 20000 && (rx1 < NB || rx2 < NB || !loc1 || !loc2); k = k + 1) begin
            if (idx1 < NB && b1_prdy) begin
                b1_cv = 1'b1; b1_csof = (idx1 == 0); b1_ceol = ((idx1 % WB) == WB - 1);
                b1_cl = vb_rl[idx1]; b1_cr = vb_rr[idx1]; sent1 = 1;
            end else begin
                b1_cv = 1'b0; b1_csof = 1'b0; b1_ceol = 1'b0; sent1 = 0;
            end
            if (idx2 < NB && b2_prdy) begin
                b2_cv = 1'b1; b2_csof = (idx2 == 0); b2_ceol = ((idx2 % WB) == WB - 1);
                b2_cl = vb_rl[idx2]; b2_cr = vb_rr[idx2]; sent2 = 1;
            end else begin
                b2_cv = 1'b0; b2_csof = 1'b0; b2_ceol = 1'b0; sent2 = 0;
            end
            @(posedge clk); #1;
            if (b1_rv) begin
                cap_b1[rx1] = b1_rdisp;
                if (b1_rdisp !== vb_gq[rx1]) de1 = de1 + 1;
                if (b1_rlum  !== vb_gl[rx1]) le1 = le1 + 1;
                if (b1_rconf !== vb_gc[rx1]) ce1 = ce1 + 1;
                if (b1_rdid) zc1 = zc1 + 1;
                rx1 = rx1 + 1;
                if (rx1 == NB) cyc1 = k + 1;
            end
            if (b2_rv) begin
                cap_b2[rx2] = b2_rdisp;
                if (b2_rdisp !== vb_gq[rx2]) de2 = de2 + 1;
                if (b2_rlum  !== vb_gl[rx2]) le2 = le2 + 1;
                if (b2_rconf !== vb_gc[rx2]) ce2 = ce2 + 1;
                if (b2_rdid) zc2 = zc2 + 1;
                rx2 = rx2 + 1;
                if (rx2 == NB) cyc2 = k + 1;
            end
            if (b1_locv) loc1 = 1;
            if (b2_locv) loc2 = 1;
            @(negedge clk);
            if (sent1) idx1 = idx1 + 1;
            if (sent2) idx2 = idx2 + 1;
        end
        eq_err = 0;
        for (k = 0; k < NB; k = k + 1)
            if (cap_b1[k] !== cap_b2[k]) eq_err = eq_err + 1;

        $display("[T5_D96_II2] rx=%0d/%0d cyc=%0d disp_err=%0d luma_err=%0d conf_err=%0d zncc=%0d rj_pk=%0d rj_err=%b loc=%0d",
                 rx1, NB, cyc1, de1, le1, ce1, zc1, b1_rjpk, b1_rjerr, loc1);
        $display("[T6_D96_II1] rx=%0d/%0d cyc=%0d disp_err=%0d luma_err=%0d conf_err=%0d zncc=%0d rj_pk=%0d rj_err=%b loc=%0d eq_vs_ii2=%0d",
                 rx2, NB, cyc2, de2, le2, ce2, zc2, b2_rjpk, b2_rjerr, loc2, eq_err);
        if (rx1 != NB || de1 != 0 || le1 != 0 || ce1 != 0 || zc1 == 0 || b1_rjerr != 4'd0 || !loc1) fail_cnt = fail_cnt + 1;
        if (rx2 != NB || de2 != 0 || le2 != 0 || ce2 != 0 || zc2 == 0 || b2_rjerr != 4'd0 || !loc2 || eq_err != 0) fail_cnt = fail_cnt + 1;

        if (fail_cnt == 0)
            $display("ALL_PASS tb_prod_chain_v61 (D32 ident/subpix/voff/WD + REAL D96 II=1/II=2 0-error PASS!)");
        else
            $display("FAIL tb_prod_chain_v61 fail_cnt=%0d", fail_cnt);
        $finish;
    end
endmodule
