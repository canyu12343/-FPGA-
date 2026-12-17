// =============================================================================
// uart_depth_replay_v6.v — OmniStereo-PG200 v6 冻结帧 160x120 D32 Q6 硬件重放与回传模块
//
// 用途 (无需网线/HDMI 即可在现有 COM9 板卡上真机验证硬件 AD-Census + 5-path SGM Q6!):
//   - 将捕获并冻结在片上 BRAM 的 160x120 双目灰度图 (19,200 px) 按 II=2/II=1 泵入真实
//     ad_census7_omni + sgm_5path_wta_fused (DMAX=32, FRAC=6, STRICT_C63=1)
//   - 同步输出每像素 {L8, R8, disp_q6[15:0], conf[7:0]} 与 CRC-16/CCITT 供 UART 回传
//   - PC 端 host_pc/com9_verify_v6.py 用 stereo_v6_golden.py 对拍 0 码差!
// =============================================================================
module uart_depth_replay_v6 #(
    parameter IMG_W = 160,
    parameter IMG_H = 120,
    parameter DMAX  = 32,
    parameter FRAC  = 6
)(
    input  wire        clk,
    input  wire        rst_n,

    // Trigger single frozen-frame replay pass
    input  wire        replay_start,
    output reg         replay_busy,
    output reg         replay_done,

    // Read interface to frozen dual 160x120 BRAM frame buffers
    output reg  [14:0] fb_raddr,
    input  wire [7:0]  fb_left_y,
    input  wire [7:0]  fb_right_y,

    // Aligned output stream (each pixel: L, R, disp_q6, conf) + running CRC-16
    output wire        out_valid,
    output wire        out_sof,
    output wire        out_eol,
    output wire [7:0]  out_left_y,
    output wire [7:0]  out_right_y,
    output wire [15:0] out_disp_q6,
    output wire [7:0]  out_conf,
    output reg  [15:0] out_frame_crc,
    output wire [3:0]  out_rjoin_err
);
    localparam integer NPIX = IMG_W * IMG_H;

    reg [14:0] rd_idx;
    reg [11:0] rx_x, rx_y;
    reg        rd_v, rd_sof, rd_eol;
    reg        st_v, st_sof, st_eol;
    reg [14:0] out_cnt;
    reg        pace_tog;

    always @(posedge clk) begin
        if (!rst_n) begin
            replay_busy <= 1'b0; replay_done <= 1'b0;
            fb_raddr <= 15'd0; rd_idx <= 15'd0;
            rx_x <= 12'd0; rx_y <= 12'd0;
            rd_v <= 1'b0; rd_sof <= 1'b0; rd_eol <= 1'b0;
            st_v <= 1'b0; st_sof <= 1'b0; st_eol <= 1'b0;
            out_cnt <= 15'd0; pace_tog <= 1'b0;
        end else begin
            replay_done <= 1'b0;
            rd_v <= 1'b0; rd_sof <= 1'b0; rd_eol <= 1'b0;
            st_v <= rd_v; st_sof <= rd_sof; st_eol <= rd_eol;
            pace_tog <= ~pace_tog;

            if (replay_start && !replay_busy) begin
                replay_busy <= 1'b1;
                rd_idx      <= 15'd0;
                rx_x        <= 12'd0;
                rx_y        <= 12'd0;
                out_cnt     <= 15'd0;
            end else if (replay_busy) begin
                // Feed frozen BRAM pixels at II=2 safe pacing
                if (rd_idx < NPIX[14:0] && pace_tog) begin
                    fb_raddr <= rd_idx;
                    rd_v     <= 1'b1;
                    rd_sof   <= (rd_idx == 15'd0);
                    rd_eol   <= (rx_x == IMG_W - 1);
                    rd_idx   <= rd_idx + 15'd1;
                    if (rx_x == IMG_W - 1) begin
                        rx_x <= 12'd0;
                        rx_y <= rx_y + 12'd1;
                    end else begin
                        rx_x <= rx_x + 12'd1;
                    end
                end
                if (out_valid) begin
                    if (out_cnt == NPIX[14:0] - 15'd1) begin
                        replay_busy <= 1'b0;
                        replay_done <= 1'b1;
                    end
                    out_cnt <= out_cnt + 15'd1;
                end
            end
        end
    end

    wire ad_v, ad_sof, ad_eol, ad_lok_u;
    wire [DMAX-1:0] ad_cv_u;
    wire [7:0] ad_lum;
    wire [DMAX*6-1:0] ad_cost;

    ad_census7_omni #(
        .IMG_W(IMG_W), .IMG_H(IMG_H), .DMAX(DMAX), .STRICT_MASK(1), .DRAIN_STRIDE(2)
    ) u_ad (
        .clk(clk), .rst_n(rst_n),
        .in_valid(st_v), .in_sof(st_sof), .in_eol(st_eol),
        .in_left(fb_left_y), .in_right(fb_right_y),
        .in_left_ok(1'b1), .in_right_ok(1'b1),
        .out_valid(ad_v), .out_sof(ad_sof), .out_eol(ad_eol),
        .out_luma(ad_lum), .out_left_ok(ad_lok_u), .out_cand_valid(ad_cv_u),
        .out_cost_vec(ad_cost)
    );

    wire post_v, post_sof, post_eol, rok_u, mok_u, fil_u, sbusy_u;
    wire [7:0] post_lum, post_conf;
    wire [15:0] post_raw_u, post_med;
    wire [19:0] rinv_u, minv_u;

    sgm_5path_wta_fused #(
        .IMG_W(IMG_W), .IMG_H(IMG_H), .DMAX(DMAX), .FRAC(FRAC),
        .USE_SWAP_BUF(1), .USE_V5_FB(0), .USE_V6_FB(1), .FB_MODE_II2(1), .STRICT_C63(1)
    ) u_sgm (
        .clk(clk), .rst_n(rst_n),
        .in_valid(ad_v), .in_sof(ad_sof), .in_eol(ad_eol),
        .in_luma(ad_lum), .in_cost_vec(ad_cost),
        .out_valid(post_v), .out_sof(post_sof), .out_eol(post_eol),
        .out_luma(post_lum), .out_raw_q4(post_raw_u), .out_disp_q4(post_med),
        .out_conf(post_conf), .out_raw_ok(rok_u), .out_med_ok(mok_u), .out_filled(fil_u),
        .out_swap_busy(sbusy_u), .out_raw_invalid_cnt(rinv_u), .out_invalid_cnt(minv_u)
    );

    // Pair frozen L/R with SGM output via rect_join_v6 (FIFO_AW=11 -> 2048 entries > 12 rows @ 160w!)
    wire rj_nf_u, rj_okl_u, rj_okr_u, rj_pois_u;
    wire [11:0] rj_ox_u, rj_oy_u;
    wire [31:0] rj_fid_u;
    wire [15:0] rj_ep_u;
    wire [11:0] rj_used_u, rj_peak_u;

    rect_join_v6 #(.IMG_W(IMG_W), .IMG_H(IMG_H), .FIFO_AW(11)) u_rj (
        .clk(clk), .rst_n(rst_n), .flush(1'b0),
        .wr_valid(st_v), .wr_sof(st_sof), .wr_eol(st_eol),
        .wr_frame_id(32'd1), .wr_cfg_epoch(16'd1),
        .wr_left_y(fb_left_y), .wr_right_y(fb_right_y), .wr_left_ok(1'b1), .wr_right_ok(1'b1),
        .wr_near_full(rj_nf_u),
        .post_valid(post_v), .post_sof(post_sof), .post_eol(post_eol),
        .post_luma(post_lum), .post_disp_q(post_med), .post_conf(post_conf),
        .out_valid(out_valid), .out_sof(out_sof), .out_eol(out_eol),
        .out_x(rj_ox_u), .out_y(rj_oy_u), .out_frame_id(rj_fid_u), .out_cfg_epoch(rj_ep_u),
        .out_left_y(out_left_y), .out_right_y(out_right_y),
        .out_left_ok(rj_okl_u), .out_right_ok(rj_okr_u),
        .out_disp_q(out_disp_q6), .out_conf(out_conf),
        .out_frame_poison(rj_pois_u),
        .stat_used(rj_used_u), .stat_peak(rj_peak_u), .stat_err_flags(out_rjoin_err)
    );

    // Lightweight running CRC-16/CCITT across disp_q6 low+high bytes for end-to-end replay verification
    function [15:0] crc16_byte;
        input [15:0] crc_in;
        input [7:0]  d;
        reg [15:0] c;
        integer b;
        begin
            c = crc_in ^ {d, 8'd0};
            for (b = 0; b < 8; b = b + 1)
                c = c[15] ? ((c << 1) ^ 16'h1021) : (c << 1);
            crc16_byte = c;
        end
    endfunction

    always @(posedge clk) begin
        if (!rst_n) begin
            out_frame_crc <= 16'hFFFF;
        end else if (out_valid) begin
            if (out_sof)
                out_frame_crc <= crc16_byte(crc16_byte(16'hFFFF, out_disp_q6[7:0]), out_disp_q6[15:8]);
            else
                out_frame_crc <= crc16_byte(crc16_byte(out_frame_crc, out_disp_q6[7:0]), out_disp_q6[15:8]);
        end
    end
endmodule
