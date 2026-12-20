// =============================================================================
// zncc11_refine_v6.v — OmniStereo-PG200 v6 同源对齐 + 窗口掩码门控 11x11 log2-ZNCC (P0.1)
//
// 相对 v5 的 P0 关键升级 (保留 363-APM 算术流水与 0 码差数学等价性):
//   1) 严格伴随推送中心像素亮度 out_luma (取自左窗中心 win_l[5][5]) 与 out_conf[7:0]
//      (按与 q_lb 相同的 5 行 BRAM + 5 列移位寄存, 随 R1..dv[6] 逐拍同步到底!)
//   2) 左右 10 行缓存扩至 9b/px ({ok, y8}), 同步追踪左 11x11 与右 11x13 全部像素有效掩码:
//      窗内任一源校正像素失效 (okL==0 或 okR==0) 立即旁路 ZNCC 并置 out_rect_invalid=1,
//      严禁将无效填黑边缘当作真实纹理参与相关!
//   3) 新增同步 flush 端口供 watchdog 复位排空, 彻底杜绝残留像素污染下一帧!
// =============================================================================
module zncc11_refine_v6 #(
    parameter IMG_W    = 1280,
    parameter IMG_H    = 720,
    parameter DMAX     = 96,
    parameter FOLD_II2 = 0
)(
    input  wire        clk,
    input  wire        rst_n,
    input  wire        flush,

    input  wire        in_valid,
    input  wire        in_sof,
    input  wire        in_eol,
    input  wire [7:0]  in_left,
    input  wire [7:0]  in_right,
    input  wire        in_left_ok,
    input  wire        in_right_ok,
    input  wire [15:0] in_med_q6,
    input  wire [7:0]  in_conf,

    output reg         out_valid,
    output reg         out_sof,
    output reg         out_eol,
    output reg  [7:0]  out_luma,
    output reg  [7:0]  out_right_luma,
    output reg  [7:0]  out_conf,
    output reg  [15:0] out_disp_q6,
    output reg         out_refined,
    output reg         out_tex_ok,
    output reg         out_curv_ok,
    output reg         out_border,
    output reg         out_rect_invalid
);
    localparam integer WIN_LAG = 5 * IMG_W + 5;
    localparam signed [23:0] TH_Q16    = -24'sd81460;   // round(131072 * log2(0.65))
    localparam signed [23:0] FLOOR_Q16 = -24'sd566484;  // round(131072 * log2(0.05))
    localparam signed [24:0] DEN_MIN   = 25'sd1891;

    // =========================================================================
    // Stage A0: 10-Row Sync 1R1W BRAM Line Buffers (9b/px) + 5-Row Q6 & Conf Buffers
    // =========================================================================
    reg [19:0] pend_pix;
    reg [15:0] drain_rem;
    reg [11:0] rx_x, rx_y, rd_x, cen_ox, cen_oy;
    reg [31:0] step_cnt;

    wire [11:0] rx_x_eff = (in_valid && in_sof) ? 12'd0 : rx_x;
    wire [11:0] rx_y_eff = (in_valid && in_sof) ? 12'd0 : rx_y;
    wire        rx_eof   = in_valid && (rx_x_eff == IMG_W - 1) && (rx_y_eff == IMG_H - 1);

    wire fresh_sof = in_valid && in_sof && (pend_pix == 20'd0);
    wire step_en   = in_valid || (drain_rem != 16'd0);
    wire [8:0]  din_l = in_valid ? {in_left_ok,  in_left}  : 9'd0;
    wire [8:0]  din_r = in_valid ? {in_right_ok, in_right} : 9'd0;
    wire [15:0] din_q = in_valid ? in_med_q6 : 16'hFFFF;
    wire [7:0]  din_c = in_valid ? in_conf   : 8'd0;

    wire [11:0] rd_x_eff = fresh_sof ? 12'd0 : rd_x;
    wire [31:0] step_eff = fresh_sof ? 32'd0 : step_cnt;
    wire        emit_now = step_en && (step_eff >= WIN_LAG) && (pend_pix != 20'd0 || in_valid);

    (* syn_ramstyle = "block_ram" *) reg [89:0] lb_l    [0:IMG_W-1];
    (* syn_ramstyle = "block_ram" *) reg [89:0] lb_r    [0:IMG_W-1];
    (* syn_ramstyle = "block_ram" *) reg [79:0] q_lb    [0:IMG_W-1];
    (* syn_ramstyle = "block_ram" *) reg [39:0] conf_lb [0:IMG_W-1];

    reg        a1_step, a1_emit;
    reg [11:0] a1_x, a1_cx, a1_cy;
    reg [8:0]  a1_din_l, a1_din_r;
    reg [15:0] a1_din_q;
    reg [7:0]  a1_din_c;
    reg [89:0] a1_lb_l, a1_lb_r;
    reg [79:0] a1_q_lb;
    reg [39:0] a1_conf_lb;

    always @(posedge clk) begin
        if (!rst_n || flush) begin
            pend_pix <= 20'd0; drain_rem <= 16'd0;
            rx_x <= 12'd0; rx_y <= 12'd0; rd_x <= 12'd0; cen_ox <= 12'd0; cen_oy <= 12'd0;
            step_cnt <= 32'd0;
            a1_step <= 1'b0; a1_emit <= 1'b0;
            a1_x <= 12'd0; a1_cx <= 12'd0; a1_cy <= 12'd0;
            a1_din_l <= 9'd0; a1_din_r <= 9'd0; a1_din_q <= 16'hFFFF; a1_din_c <= 8'd0;
            a1_lb_l <= 90'd0; a1_lb_r <= 90'd0; a1_q_lb <= {5{16'hFFFF}}; a1_conf_lb <= 40'd0;
        end else begin
            if (in_valid) begin
                if (rx_x_eff == IMG_W - 1) begin
                    rx_x <= 12'd0;
                    rx_y <= (rx_y_eff == IMG_H - 1) ? 12'd0 : (rx_y_eff + 12'd1);
                end else begin
                    rx_x <= rx_x_eff + 12'd1;
                    rx_y <= rx_y_eff;
                end
            end
            if (rx_eof)
                drain_rem <= WIN_LAG[15:0];
            else if (!in_valid && drain_rem != 16'd0)
                drain_rem <= drain_rem - 16'd1;

            case ({in_valid, emit_now})
                2'b10: pend_pix <= pend_pix + 20'd1;
                2'b01: pend_pix <= pend_pix - 20'd1;
                default: pend_pix <= pend_pix;
            endcase

            a1_step  <= step_en;
            a1_emit  <= emit_now;
            a1_x     <= rd_x_eff;
            a1_din_l <= din_l;
            a1_din_r <= din_r;
            a1_din_q <= din_q;
            a1_din_c <= din_c;

            if (step_en) begin
                a1_lb_l    <= lb_l[rd_x_eff];
                a1_lb_r    <= lb_r[rd_x_eff];
                a1_q_lb    <= q_lb[rd_x_eff];
                a1_conf_lb <= conf_lb[rd_x_eff];

                rd_x <= (rd_x_eff == IMG_W - 1) ? 12'd0 : (rd_x_eff + 12'd1);
                if (fresh_sof) begin
                    step_cnt <= 32'd1;
                    cen_ox   <= 12'd0; cen_oy <= 12'd0;
                    a1_cx    <= 12'd0; a1_cy  <= 12'd0;
                end else begin
                    step_cnt <= step_cnt + 32'd1;
                    a1_cx    <= cen_ox;
                    a1_cy    <= cen_oy;
                    if (emit_now) begin
                        if (cen_ox == IMG_W - 1) begin
                            cen_ox <= 12'd0;
                            cen_oy <= (cen_oy == IMG_H - 1) ? 12'd0 : (cen_oy + 12'd1);
                        end else begin
                            cen_ox <= cen_ox + 12'd1;
                        end
                    end
                end
            end
        end
    end

    // =========================================================================
    // Stage A1 -> A1b: Write back BRAMs + Capture 11-row cols + ok bits + Square
    // =========================================================================
    wire [7:0] col_l_w [0:10];
    wire [7:0] col_r_w [0:10];
    wire [10:0] col_ok_l_bits, col_ok_r_bits;
    genvar gr;
    generate
        for (gr = 0; gr < 10; gr = gr + 1) begin : gen_col_unpack
            assign col_l_w[gr]       = a1_lb_l[(9-gr)*9 +: 8];
            assign col_ok_l_bits[gr] = a1_lb_l[(9-gr)*9 + 8];
            assign col_r_w[gr]       = a1_lb_r[(9-gr)*9 +: 8];
            assign col_ok_r_bits[gr] = a1_lb_r[(9-gr)*9 + 8];
        end
    endgenerate
    assign col_l_w[10]       = a1_din_l[7:0];
    assign col_ok_l_bits[10] = a1_din_l[8];
    assign col_r_w[10]       = a1_din_r[7:0];
    assign col_ok_r_bits[10] = a1_din_r[8];

    reg [15:0] q_sh    [0:4];
    reg [7:0]  conf_sh [0:4];
    reg        a1b_step, a1b_emit;
    reg [11:0] a1b_cx, a1b_cy;
    reg [15:0] a1b_q;
    reg [7:0]  a1b_conf;
    reg        a1b_col_ok_l, a1b_col_ok_r;
    reg [7:0]  a1b_col_l [0:10];
    reg [7:0]  a1b_col_r [0:10];
    reg [15:0] a1b_sql   [0:10];
    reg [15:0] a1b_sqr   [0:10];

    integer ri, ci, ki, bi;
    always @(posedge clk) begin
        if (!rst_n || flush) begin
            a1b_step <= 1'b0; a1b_emit <= 1'b0;
            a1b_cx <= 12'd0; a1b_cy <= 12'd0; a1b_q <= 16'hFFFF; a1b_conf <= 8'd0;
            a1b_col_ok_l <= 1'b0; a1b_col_ok_r <= 1'b0;
            for (ri = 0; ri < 5; ri = ri + 1) begin q_sh[ri] <= 16'hFFFF; conf_sh[ri] <= 8'd0; end
            for (ri = 0; ri < 11; ri = ri + 1) begin
                a1b_col_l[ri] <= 8'd0; a1b_col_r[ri] <= 8'd0;
                a1b_sql[ri] <= 16'd0;  a1b_sqr[ri] <= 16'd0;
            end
        end else begin
            a1b_step <= a1_step;
            a1b_emit <= a1_emit;
            a1b_cx   <= a1_cx;
            a1b_cy   <= a1_cy;
            if (a1_step) begin
                lb_l[a1_x]    <= {a1_lb_l[80:0],    a1_din_l};
                lb_r[a1_x]    <= {a1_lb_r[80:0],    a1_din_r};
                q_lb[a1_x]    <= {a1_q_lb[63:0],    a1_din_q};
                conf_lb[a1_x] <= {a1_conf_lb[31:0], a1_din_c};

                q_sh[0]    <= a1_q_lb[79:64];
                conf_sh[0] <= a1_conf_lb[39:32];
                for (ri = 1; ri < 5; ri = ri + 1) begin
                    q_sh[ri]    <= q_sh[ri - 1];
                    conf_sh[ri] <= conf_sh[ri - 1];
                end
                a1b_q    <= q_sh[4];
                a1b_conf <= conf_sh[4];

                a1b_col_ok_l <= &col_ok_l_bits;
                a1b_col_ok_r <= &col_ok_r_bits;
                for (ri = 0; ri < 11; ri = ri + 1) begin
                    a1b_col_l[ri] <= col_l_w[ri];
                    a1b_col_r[ri] <= col_r_w[ri];
                    a1b_sql[ri]   <= col_l_w[ri] * col_l_w[ri];
                    a1b_sqr[ri]   <= col_r_w[ri] * col_r_w[ri];
                end
            end
        end
    end

    // =========================================================================
    // Stage A2: Column sums + Left 11x11 shift window + Mod-16 Right Bank (121b w/ ok!)
    // =========================================================================
    reg [11:0] cl_sum_w, cr_sum_w;
    reg [19:0] cl_sq_w, cr_sq_w;
    always @(*) begin
        cl_sum_w = 12'd0; cr_sum_w = 12'd0;
        cl_sq_w  = 20'd0; cr_sq_w  = 20'd0;
        for (ri = 0; ri < 11; ri = ri + 1) begin
            cl_sum_w = cl_sum_w + {4'd0, a1b_col_l[ri]};
            cr_sum_w = cr_sum_w + {4'd0, a1b_col_r[ri]};
            cl_sq_w  = cl_sq_w  + {4'd0, a1b_sql[ri]};
            cr_sq_w  = cr_sq_w  + {4'd0, a1b_sqr[ri]};
        end
    end

    // Same raster coordinate as left; independent of the disparity candidate.
    reg [47:0] right_center;
    always @(posedge clk) begin
        if (!rst_n || flush) right_center<=0;
        else if (a1b_step) right_center<={right_center[39:0],a1b_col_r[5]};
    end
    reg [7:0]   win_l     [0:10][0:10];
    reg [11:0]  cl_sum_sh [0:10];
    reg [19:0]  cl_sq_sh  [0:10];
    reg [10:0]  cl_ok_sh;
    reg [120:0] rbank     [0:15][0:7]; // [120]=col_ok_r, [119:100]=cr_sq, [99:88]=cr_sum, [87:0]=11x8b
    reg [6:0]   r_wptr;

    wire [87:0] cr_col_pack = {
        a1b_col_r[10], a1b_col_r[9], a1b_col_r[8], a1b_col_r[7], a1b_col_r[6],
        a1b_col_r[5],  a1b_col_r[4], a1b_col_r[3], a1b_col_r[2], a1b_col_r[1], a1b_col_r[0]
    };

    reg        a2_v, a2_sof, a2_eol;
    reg [11:0] a2_cx, a2_cy;
    reg [15:0] a2_q;
    reg [7:0]  a2_conf;
    reg [6:0]  a2_wptr_prev;

    always @(posedge clk) begin
        if (!rst_n || flush) begin
            r_wptr <= 7'd0; cl_ok_sh <= 11'd0;
            a2_v <= 1'b0; a2_sof <= 1'b0; a2_eol <= 1'b0;
            a2_cx <= 12'd0; a2_cy <= 12'd0; a2_q <= 16'hFFFF; a2_conf <= 8'd0; a2_wptr_prev <= 7'd0;
            for (ci = 0; ci < 11; ci = ci + 1) begin
                cl_sum_sh[ci] <= 12'd0; cl_sq_sh[ci] <= 20'd0;
                for (ri = 0; ri < 11; ri = ri + 1) win_l[ri][ci] <= 8'd0;
            end
        end else begin
            a2_v    <= a1b_emit;
            a2_sof  <= a1b_emit && (a1b_cx == 12'd0) && (a1b_cy == 12'd0);
            a2_eol  <= a1b_emit && (a1b_cx == IMG_W - 1);
            a2_cx   <= a1b_cx;
            a2_cy   <= a1b_cy;
            a2_q    <= a1b_q;
            a2_conf <= a1b_conf;

            if (a1b_step) begin
                for (ri = 0; ri < 11; ri = ri + 1) begin
                    for (ci = 0; ci < 10; ci = ci + 1)
                        win_l[ri][ci] <= win_l[ri][ci + 1];
                    win_l[ri][10] <= a1b_col_l[ri];
                end
                for (ci = 0; ci < 10; ci = ci + 1) begin
                    cl_sum_sh[ci] <= cl_sum_sh[ci + 1];
                    cl_sq_sh[ci]  <= cl_sq_sh[ci + 1];
                end
                cl_sum_sh[10] <= cl_sum_w;
                cl_sq_sh[10]  <= cl_sq_w;
                cl_ok_sh      <= {cl_ok_sh[9:0], a1b_col_ok_l};

                rbank[r_wptr[3:0]][r_wptr[6:4]] <= {a1b_col_ok_r, cr_sq_w, cr_sum_w, cr_col_pack};
                a2_wptr_prev <= r_wptr;
                r_wptr       <= r_wptr + 7'd1;
            end
        end
    end

    reg [14:0] sumL_comb;
    reg [22:0] sumL2_comb;
    always @(*) begin
        sumL_comb  = 15'd0;
        sumL2_comb = 23'd0;
        for (ci = 0; ci < 11; ci = ci + 1) begin
            sumL_comb  = sumL_comb  + {3'd0, cl_sum_sh[ci]};
            sumL2_comb = sumL2_comb + {3'd0, cl_sq_sh[ci]};
        end
    end

    // =========================================================================
    // Stage R1: Banked 8:1 Select from 16 Right Banks + Capture Center Luma & Left Window Mask
    // =========================================================================
    wire [16:0] q_plus_32 = {1'b0, a2_q} + 17'd32;
    wire [10:0] d_cand_w  = q_plus_32[16:6];
    wire        border_w  = (a2_cy < 12'd5) || (a2_cy >= (IMG_H - 5)) ||
                            (a2_cx < 12'd6) || (a2_cx >= (IMG_W - 6)) ||
                            (a2_q != 16'hFFFF && ((d_cand_w == 11'd0) || (a2_cx <= (d_cand_w + 11'd5))));
    wire        win_l_ok  = &cl_ok_sh;
    wire        do_ref_w  = (a2_q != 16'hFFFF) && !border_w && (d_cand_w < DMAX) && win_l_ok;

    wire [6:0]  lag_oldest = d_cand_w[6:0] + 7'd11;
    wire [6:0]  base_addr  = a2_wptr_prev - lag_oldest;

    reg         r1_v, r1_sof, r1_eol, r1_do_ref, r1_border, r1_l_ok;
    reg [15:0]  r1_q;
    reg [7:0]   r1_d, r1_conf; reg [15:0] r1_luma;
    reg [3:0]   r1_rot;
    reg [14:0]  r1_sumL;
    reg [22:0]  r1_sumL2;
    reg [7:0]   r1_win_l [0:10][0:10];
    reg [120:0] r1_bank  [0:15];

    reg [2:0]   slot_sel;
    always @(posedge clk) begin
        if (!rst_n || flush) begin
            r1_v <= 1'b0; r1_sof <= 1'b0; r1_eol <= 1'b0;
            r1_do_ref <= 1'b0; r1_border <= 1'b0; r1_l_ok <= 1'b0;
            r1_q <= 16'hFFFF; r1_d <= 8'd0; r1_luma <= 8'd0; r1_conf <= 8'd0; r1_rot <= 4'd0;
            r1_sumL <= 15'd0; r1_sumL2 <= 23'd0;
        end else begin
            r1_v      <= a2_v;
            r1_sof    <= a2_sof;
            r1_eol    <= a2_eol;
            r1_do_ref <= do_ref_w;
            r1_border <= border_w;
            r1_l_ok   <= win_l_ok;
            r1_q      <= a2_q;
            r1_d      <= d_cand_w[7:0];
            r1_luma   <= {right_center[47:40],win_l[5][5]}; // EXACT center pixel of 11x11 left window!
            r1_conf   <= a2_conf;
            r1_rot    <= base_addr[3:0];
            r1_sumL   <= sumL_comb;
            r1_sumL2  <= sumL2_comb;
            for (ri = 0; ri < 11; ri = ri + 1)
                for (ci = 0; ci < 11; ci = ci + 1)
                    r1_win_l[ri][ci] <= win_l[ri][ci];
            for (bi = 0; bi < 16; bi = bi + 1) begin
                slot_sel = base_addr[6:4] + ((bi[3:0] < base_addr[3:0]) ? 3'd1 : 3'd0);
                r1_bank[bi] <= rbank[bi][slot_sel];
            end
        end
    end

    // =========================================================================
    // Stage R2: 16-to-13 Barrel Rotate + Right 11x13 Window Validity Gate
    // =========================================================================
    reg         r2_v, r2_sof, r2_eol, r2_do_ref, r2_border, r2_rect_inv;
    reg [15:0]  r2_q;
    reg [7:0]   r2_d, r2_conf; reg [15:0] r2_luma;
    reg [14:0]  r2_sumL;
    reg [22:0]  r2_sumL2;
    reg [7:0]   r2_win_l [0:10][0:10];
    reg [120:0] r2_col_r [0:12];

    reg [3:0]   rot_idx;
    reg         all_r_ok;
    always @(posedge clk) begin
        if (!rst_n || flush) begin
            r2_v <= 1'b0; r2_sof <= 1'b0; r2_eol <= 1'b0;
            r2_do_ref <= 1'b0; r2_border <= 1'b0; r2_rect_inv <= 1'b0;
            r2_q <= 16'hFFFF; r2_d <= 8'd0; r2_luma <= 8'd0; r2_conf <= 8'd0;
            r2_sumL <= 15'd0; r2_sumL2 <= 23'd0;
        end else begin
            all_r_ok = 1'b1;
            for (ci = 0; ci < 13; ci = ci + 1) begin
                rot_idx = r1_rot + ci[3:0];
                r2_col_r[ci] <= r1_bank[rot_idx];
                if (!r1_bank[rot_idx][120]) all_r_ok = 1'b0;
            end
            r2_v        <= r1_v;
            r2_sof      <= r1_sof;
            r2_eol      <= r1_eol;
            r2_do_ref   <= r1_do_ref && all_r_ok;
            r2_border   <= r1_border;
            r2_rect_inv <= !r1_border && (!r1_l_ok || !all_r_ok);
            r2_q        <= r1_q;
            r2_d        <= r1_d;
            r2_luma     <= r1_luma;
            r2_conf     <= r1_conf;
            r2_sumL     <= r1_sumL;
            r2_sumL2    <= r1_sumL2;
            for (ri = 0; ri < 11; ri = ri + 1)
                for (ci = 0; ci < 11; ci = ci + 1)
                    r2_win_l[ri][ci] <= r1_win_l[ri][ci];
        end
    end

    // =========================================================================
    // Stage M0: 363 Parallel u8 x u8 Multipliers (3 candidates x 11x11 -> APMs!)
    // =========================================================================
    reg         m0_v, m0_sof, m0_eol, m0_do_ref, m0_border, m0_rect_inv;
    reg [15:0]  m0_q;
    reg [7:0]   m0_d, m0_conf; reg [15:0] m0_luma;
    reg [14:0]  m0_sumL;
    reg [22:0]  m0_sumL2;
    reg [14:0]  m0_sumR  [0:2];
    reg [22:0]  m0_sumR2 [0:2];
    (* use_dsp = "yes" *) reg [15:0] m0_prod [0:2][0:10][0:10];

    reg [14:0]  tmp_sr;
    reg [22:0]  tmp_sr2;
    reg [7:0]   r_pix;

    always @(posedge clk) begin
        if (!rst_n || flush) begin
            m0_v <= 1'b0; m0_sof <= 1'b0; m0_eol <= 1'b0;
            m0_do_ref <= 1'b0; m0_border <= 1'b0; m0_rect_inv <= 1'b0;
            m0_q <= 16'hFFFF; m0_d <= 8'd0; m0_luma <= 8'd0; m0_conf <= 8'd0;
            m0_sumL <= 15'd0; m0_sumL2 <= 23'd0;
            for (ki = 0; ki < 3; ki = ki + 1) begin m0_sumR[ki] <= 15'd0; m0_sumR2[ki] <= 23'd0; end
        end else begin
            m0_v <= r2_v; m0_sof <= r2_sof; m0_eol <= r2_eol;
            m0_do_ref <= r2_do_ref; m0_border <= r2_border; m0_rect_inv <= r2_rect_inv;
            m0_q <= r2_q; m0_d <= r2_d; m0_luma <= r2_luma; m0_conf <= r2_conf;
            m0_sumL <= r2_sumL; m0_sumL2 <= r2_sumL2;
            for (ki = 0; ki < 3; ki = ki + 1) begin
                tmp_sr  = 15'd0;
                tmp_sr2 = 23'd0;
                for (ci = 0; ci < 11; ci = ci + 1) begin
                    tmp_sr  = tmp_sr  + {3'd0, r2_col_r[ci + (2 - ki)][99:88]};
                    tmp_sr2 = tmp_sr2 + {3'd0, r2_col_r[ci + (2 - ki)][119:100]};
                    for (ri = 0; ri < 11; ri = ri + 1) begin
                        r_pix = r2_col_r[ci + (2 - ki)][ri*8 +: 8];
                        m0_prod[ki][ri][ci] <= r2_win_l[ri][ci] * r_pix;
                    end
                end
                m0_sumR[ki]  <= tmp_sr;
                m0_sumR2[ki] <= tmp_sr2;
            end
        end
    end

    // =========================================================================
    // Stages M1 -> M2 -> M3: Balanced Adder Tree + Variance/Covariance APMs
    // =========================================================================
    reg        m1_v, m1_sof, m1_eol, m1_do_ref, m1_border, m1_rinv;
    reg [15:0] m1_q; reg [7:0] m1_d, m1_conf; reg [15:0] m1_luma;
    reg [14:0] m1_sumL, m1_sumR [0:2];
    reg [22:0] m1_sumL2, m1_sumR2 [0:2];
    reg [19:0] m1_rsum [0:2][0:10];

    reg        m2_v, m2_sof, m2_eol, m2_do_ref, m2_border, m2_rinv;
    reg [15:0] m2_q; reg [7:0] m2_d, m2_conf; reg [15:0] m2_luma;
    reg [14:0] m2_sumL, m2_sumR [0:2];
    reg [22:0] m2_sumL2, m2_sumR2 [0:2];
    reg [21:0] m2_gsum [0:2][0:2];

    reg        m3_v, m3_sof, m3_eol, m3_do_ref, m3_border, m3_rinv;
    reg [15:0] m3_q; reg [7:0] m3_d, m3_conf; reg [15:0] m3_luma;
    reg [29:0] m3_121_l2, m3_ll;
    reg [29:0] m3_121_r2 [0:2], m3_rr [0:2];
    reg [29:0] m3_121_lr [0:2], m3_lr [0:2];

    reg [19:0] row_acc;
    reg [22:0] sum_lr_w;

    always @(posedge clk) begin
        if (!rst_n || flush) begin
            m1_v <= 1'b0; m2_v <= 1'b0; m3_v <= 1'b0;
            m1_sof <= 1'b0; m1_eol <= 1'b0; m1_do_ref <= 1'b0; m1_border <= 1'b0; m1_rinv <= 1'b0;
            m1_q <= 16'hFFFF; m1_d <= 8'd0; m1_luma <= 8'd0; m1_conf <= 8'd0;
            m2_sof <= 1'b0; m2_eol <= 1'b0; m2_do_ref <= 1'b0; m2_border <= 1'b0; m2_rinv <= 1'b0;
            m2_q <= 16'hFFFF; m2_d <= 8'd0; m2_luma <= 8'd0; m2_conf <= 8'd0;
            m3_sof <= 1'b0; m3_eol <= 1'b0; m3_do_ref <= 1'b0; m3_border <= 1'b0; m3_rinv <= 1'b0;
            m3_q <= 16'hFFFF; m3_d <= 8'd0; m3_luma <= 8'd0; m3_conf <= 8'd0;
            m1_sumL <= 15'd0; m1_sumL2 <= 23'd0; m2_sumL <= 15'd0; m2_sumL2 <= 23'd0;
            m3_121_l2 <= 30'd0; m3_ll <= 30'd0;
            for (ki = 0; ki < 3; ki = ki + 1) begin
                m1_sumR[ki] <= 15'd0; m1_sumR2[ki] <= 23'd0;
                m2_sumR[ki] <= 15'd0; m2_sumR2[ki] <= 23'd0;
                m3_121_r2[ki] <= 30'd0; m3_rr[ki] <= 30'd0;
                m3_121_lr[ki] <= 30'd0; m3_lr[ki] <= 30'd0;
            end
        end else begin
            m1_v <= m0_v; m1_sof <= m0_sof; m1_eol <= m0_eol;
            m1_do_ref <= m0_do_ref; m1_border <= m0_border; m1_rinv <= m0_rect_inv;
            m1_q <= m0_q; m1_d <= m0_d; m1_luma <= m0_luma; m1_conf <= m0_conf;
            m1_sumL <= m0_sumL; m1_sumL2 <= m0_sumL2;
            for (ki = 0; ki < 3; ki = ki + 1) begin
                m1_sumR[ki] <= m0_sumR[ki]; m1_sumR2[ki] <= m0_sumR2[ki];
                for (ri = 0; ri < 11; ri = ri + 1) begin
                    row_acc = 20'd0;
                    for (ci = 0; ci < 11; ci = ci + 1)
                        row_acc = row_acc + {4'd0, m0_prod[ki][ri][ci]};
                    m1_rsum[ki][ri] <= row_acc;
                end
            end

            m2_v <= m1_v; m2_sof <= m1_sof; m2_eol <= m1_eol;
            m2_do_ref <= m1_do_ref; m2_border <= m1_border; m2_rinv <= m1_rinv;
            m2_q <= m1_q; m2_d <= m1_d; m2_luma <= m1_luma; m2_conf <= m1_conf;
            m2_sumL <= m1_sumL; m2_sumL2 <= m1_sumL2;
            for (ki = 0; ki < 3; ki = ki + 1) begin
                m2_sumR[ki]  <= m1_sumR[ki]; m2_sumR2[ki] <= m1_sumR2[ki];
                m2_gsum[ki][0] <= {2'd0, m1_rsum[ki][0]} + {2'd0, m1_rsum[ki][1]} + {2'd0, m1_rsum[ki][2]} + {2'd0, m1_rsum[ki][3]};
                m2_gsum[ki][1] <= {2'd0, m1_rsum[ki][4]} + {2'd0, m1_rsum[ki][5]} + {2'd0, m1_rsum[ki][6]} + {2'd0, m1_rsum[ki][7]};
                m2_gsum[ki][2] <= {2'd0, m1_rsum[ki][8]} + {2'd0, m1_rsum[ki][9]} + {2'd0, m1_rsum[ki][10]};
            end

            m3_v <= m2_v; m3_sof <= m2_sof; m3_eol <= m2_eol;
            m3_do_ref <= m2_do_ref; m3_border <= m2_border; m3_rinv <= m2_rinv;
            m3_q <= m2_q; m3_d <= m2_d; m3_luma <= m2_luma; m3_conf <= m2_conf;
            m3_121_l2 <= 30'd121 * {7'd0, m2_sumL2};
            m3_ll     <= {15'd0, m2_sumL} * {15'd0, m2_sumL};
            for (ki = 0; ki < 3; ki = ki + 1) begin
                sum_lr_w = {1'b0, m2_gsum[ki][0]} + {1'b0, m2_gsum[ki][1]} + {1'b0, m2_gsum[ki][2]};
                m3_121_r2[ki] <= 30'd121 * {7'd0, m2_sumR2[ki]};
                m3_rr[ki]     <= {15'd0, m2_sumR[ki]} * {15'd0, m2_sumR[ki]};
                m3_121_lr[ki] <= 30'd121 * {7'd0, sum_lr_w};
                m3_lr[ki]     <= {15'd0, m2_sumL} * {15'd0, m2_sumR[ki]};
            end
        end
    end

    // =========================================================================
    // Stage V0 -> 7 Parallel log2_q16_v5 -> T0 -> 6-Stage Divider -> Output
    // =========================================================================
    reg        v0_v, v0_sof, v0_eol, v0_do_ref, v0_border, v0_rinv;
    reg [15:0] v0_q; reg [7:0] v0_d, v0_conf; reg [15:0] v0_luma;
    reg [30:0] v0_vl, v0_vr [0:2], v0_k [0:2];

    wire signed [31:0] vl_diff = $signed({2'b0, m3_121_l2}) - $signed({2'b0, m3_ll});
    reg  signed [31:0] vr_diff, k_diff;

    always @(posedge clk) begin
        if (!rst_n || flush) begin
            v0_v <= 1'b0; v0_sof <= 1'b0; v0_eol <= 1'b0;
            v0_do_ref <= 1'b0; v0_border <= 1'b0; v0_rinv <= 1'b0;
            v0_q <= 16'hFFFF; v0_d <= 8'd0; v0_luma <= 8'd0; v0_conf <= 8'd0;
            v0_vl <= 31'd0;
            for (ki = 0; ki < 3; ki = ki + 1) begin v0_vr[ki] <= 31'd0; v0_k[ki] <= 31'd0; end
        end else begin
            v0_v <= m3_v; v0_sof <= m3_sof; v0_eol <= m3_eol;
            v0_do_ref <= m3_do_ref; v0_border <= m3_border; v0_rinv <= m3_rinv;
            v0_q <= m3_q; v0_d <= m3_d; v0_luma <= m3_luma; v0_conf <= m3_conf;
            v0_vl <= (vl_diff > 32'sd0) ? vl_diff[30:0] : 31'd0;
            for (ki = 0; ki < 3; ki = ki + 1) begin
                vr_diff = $signed({2'b0, m3_121_r2[ki]}) - $signed({2'b0, m3_rr[ki]});
                k_diff  = $signed({2'b0, m3_121_lr[ki]}) - $signed({2'b0, m3_lr[ki]});
                v0_vr[ki] <= (vr_diff > 32'sd0) ? vr_diff[30:0] : 31'd0;
                v0_k[ki]  <= (k_diff  > 32'sd0) ? k_diff[30:0]  : 31'd0;
            end
        end
    end

    wire        lg_v_u, lg_vl_pos;
    wire [20:0] lg_vl;
    wire [2:0]  lg_vr_pos, lg_k_pos;
    wire [20:0] lg_vr [0:2], lg_k [0:2];

    log2_q16_v5 u_lg_vl (.clk(clk), .rst_n(rst_n && !flush), .in_valid(v0_v), .in_x(v0_vl), .out_valid(lg_v_u), .out_pos(lg_vl_pos), .out_lg_q16(lg_vl));
    genvar gk;
    generate
        for (gk = 0; gk < 3; gk = gk + 1) begin : gen_lg
            wire dummy_v1, dummy_v2;
            log2_q16_v5 u_lg_vr (.clk(clk), .rst_n(rst_n && !flush), .in_valid(v0_v), .in_x(v0_vr[gk]), .out_valid(dummy_v1), .out_pos(lg_vr_pos[gk]), .out_lg_q16(lg_vr[gk]));
            log2_q16_v5 u_lg_k  (.clk(clk), .rst_n(rst_n && !flush), .in_valid(v0_v), .in_x(v0_k[gk]),  .out_valid(dummy_v2), .out_pos(lg_k_pos[gk]),  .out_lg_q16(lg_k[gk]));
        end
    endgenerate

    reg [2:0]  lm_v, lm_sof, lm_eol, lm_ref, lm_brd, lm_rinv;
    reg [15:0] lm_q [0:2];
    reg [7:0]  lm_d [0:2], lm_conf [0:2]; reg [15:0] lm_luma [0:2];
    always @(posedge clk) begin
        if (!rst_n || flush) begin
            lm_v <= 3'd0; lm_sof <= 3'd0; lm_eol <= 3'd0; lm_ref <= 3'd0; lm_brd <= 3'd0; lm_rinv <= 3'd0;
            for (ki = 0; ki < 3; ki = ki + 1) begin
                lm_q[ki] <= 16'hFFFF; lm_d[ki] <= 8'd0; lm_luma[ki] <= 8'd0; lm_conf[ki] <= 8'd0;
            end
        end else begin
            lm_v    <= {lm_v[1:0],    v0_v};
            lm_sof  <= {lm_sof[1:0],  v0_sof};
            lm_eol  <= {lm_eol[1:0],  v0_eol};
            lm_ref  <= {lm_ref[1:0],  v0_do_ref};
            lm_brd  <= {lm_brd[1:0],  v0_border};
            lm_rinv <= {lm_rinv[1:0], v0_rinv};
            lm_q[0] <= v0_q; lm_q[1] <= lm_q[0]; lm_q[2] <= lm_q[1];
            lm_d[0] <= v0_d; lm_d[1] <= lm_d[0]; lm_d[2] <= lm_d[1];
            lm_luma[0] <= v0_luma; lm_luma[1] <= lm_luma[0]; lm_luma[2] <= lm_luma[1];
            lm_conf[0] <= v0_conf; lm_conf[1] <= lm_conf[0]; lm_conf[2] <= lm_conf[1];
        end
    end

    reg        t0_v, t0_sof, t0_eol, t0_ref, t0_brd, t0_rinv;
    reg [15:0] t0_q; reg [7:0] t0_d, t0_conf; reg [15:0] t0_luma;
    reg signed [23:0] t0_t [0:2];
    reg signed [23:0] raw_tk;

    always @(posedge clk) begin
        if (!rst_n || flush) begin
            t0_v <= 1'b0; t0_sof <= 1'b0; t0_eol <= 1'b0;
            t0_ref <= 1'b0; t0_brd <= 1'b0; t0_rinv <= 1'b0;
            t0_q <= 16'hFFFF; t0_d <= 8'd0; t0_luma <= 8'd0; t0_conf <= 8'd0;
            for (ki = 0; ki < 3; ki = ki + 1) t0_t[ki] <= FLOOR_Q16;
        end else begin
            t0_v <= lm_v[2]; t0_sof <= lm_sof[2]; t0_eol <= lm_eol[2];
            t0_ref <= lm_ref[2]; t0_brd <= lm_brd[2]; t0_rinv <= lm_rinv[2];
            t0_q <= lm_q[2]; t0_d <= lm_d[2]; t0_luma <= lm_luma[2]; t0_conf <= lm_conf[2];
            for (ki = 0; ki < 3; ki = ki + 1) begin
                if (lg_vl_pos && lg_vr_pos[ki] && lg_k_pos[ki]) begin
                    raw_tk = $signed({2'b0, lg_k[ki], 1'b0}) - $signed({3'b0, lg_vl}) - $signed({3'b0, lg_vr[ki]});
                    t0_t[ki] <= (raw_tk > FLOOR_Q16) ? raw_tk : FLOOR_Q16;
                end else begin
                    t0_t[ki] <= FLOOR_Q16;
                end
            end
        end
    end

    wire               tex_ok_w  = t0_ref && (t0_t[1] >= TH_Q16);
    wire               peak_ok_w = tex_ok_w && (t0_t[1] >= t0_t[0]) && (t0_t[1] >= t0_t[2]);
    wire signed [24:0] den_w     = $signed({t0_t[1][23], t0_t[1]}) + $signed({t0_t[1][23], t0_t[1]})
                                 - $signed({t0_t[0][23], t0_t[0]}) - $signed({t0_t[2][23], t0_t[2]});
    wire               curv_ok_w = peak_ok_w && (den_w > DEN_MIN);
    wire signed [24:0] diff_20   = $signed({t0_t[2][23], t0_t[2]}) - $signed({t0_t[0][23], t0_t[0]});
    wire signed [31:0] num_w     = ($signed({diff_20[24], diff_20, 6'd0})) + {{7{den_w[24]}}, den_w};
    wire [31:0]        den2_u    = {6'd0, den_w[24:0], 1'b0};
    wire               num_neg_w = num_w[31];
    wire [31:0]        abs_num_w = num_neg_w ? (~num_w + 32'd1) : num_w;
    wire [31:0]        div_num_w = num_neg_w ? (abs_num_w + den2_u - 32'd1) : abs_num_w;

    reg        dv_v    [0:6], dv_sof  [0:6], dv_eol  [0:6];
    reg        dv_en   [0:6], dv_tex  [0:6], dv_brd  [0:6], dv_rinv [0:6], dv_neg [0:6];
    reg [15:0] dv_q    [0:6];
    reg [7:0]  dv_d    [0:6], dv_conf [0:6]; reg [15:0] dv_luma [0:6];
    reg [31:0] dv_rem  [0:6], dv_den  [0:6];
    reg [5:0]  dv_quot [0:6];

    integer si;
    reg [36:0] shifted_den;
    always @(posedge clk) begin
        if (!rst_n || flush) begin
            for (si = 0; si <= 6; si = si + 1) begin
                dv_v[si] <= 1'b0; dv_sof[si] <= 1'b0; dv_eol[si] <= 1'b0;
                dv_en[si] <= 1'b0; dv_tex[si] <= 1'b0; dv_brd[si] <= 1'b0; dv_rinv[si] <= 1'b0; dv_neg[si] <= 1'b0;
                dv_q[si] <= 16'hFFFF; dv_d[si] <= 8'd0; dv_luma[si] <= 8'd0; dv_conf[si] <= 8'd0;
                dv_rem[si] <= 32'd0; dv_den[si] <= 32'd1; dv_quot[si] <= 6'd0;
            end
            out_valid <= 1'b0; out_sof <= 1'b0; out_eol <= 1'b0;
            out_luma <= 8'd0; out_right_luma<=0; out_conf <= 8'd0; out_disp_q6 <= 16'hFFFF;
            out_refined <= 1'b0; out_tex_ok <= 1'b0; out_curv_ok <= 1'b0;
            out_border <= 1'b0; out_rect_invalid <= 1'b0;
        end else begin
            dv_v[0]    <= t0_v;   dv_sof[0]  <= t0_sof; dv_eol[0]  <= t0_eol;
            dv_en[0]   <= curv_ok_w; dv_tex[0] <= tex_ok_w; dv_brd[0] <= t0_brd; dv_rinv[0] <= t0_rinv;
            dv_neg[0]  <= num_neg_w; dv_q[0] <= t0_q; dv_d[0] <= t0_d;
            dv_luma[0] <= t0_luma;   dv_conf[0] <= t0_conf;
            dv_rem[0]  <= div_num_w; dv_den[0] <= curv_ok_w ? den2_u : 32'd1; dv_quot[0] <= 6'd0;

            for (si = 0; si < 6; si = si + 1) begin
                dv_v[si+1]    <= dv_v[si];    dv_sof[si+1]  <= dv_sof[si];  dv_eol[si+1]  <= dv_eol[si];
                dv_en[si+1]   <= dv_en[si];   dv_tex[si+1]  <= dv_tex[si];  dv_brd[si+1]  <= dv_brd[si];
                dv_rinv[si+1] <= dv_rinv[si]; dv_neg[si+1]  <= dv_neg[si];
                dv_q[si+1]    <= dv_q[si];    dv_d[si+1]    <= dv_d[si];
                dv_luma[si+1] <= dv_luma[si]; dv_conf[si+1] <= dv_conf[si];
                dv_den[si+1]  <= dv_den[si];
                shifted_den = {5'd0, dv_den[si]} << (5 - si);
                if ({5'd0, dv_rem[si]} >= shifted_den) begin
                    dv_rem[si+1]  <= dv_rem[si] - shifted_den[31:0];
                    dv_quot[si+1] <= dv_quot[si] | (6'd1 << (5 - si));
                end else begin
                    dv_rem[si+1]  <= dv_rem[si];
                    dv_quot[si+1] <= dv_quot[si];
                end
            end

            out_valid        <= dv_v[6];
            out_sof          <= dv_sof[6];
            out_eol          <= dv_eol[6];
            {out_right_luma,out_luma} <= dv_luma[6];
            // Embed ZNCC refined/tex_ok status into confidence bits [7:6] while preserving SGM bits [5:0]!
            out_conf         <= {dv_en[6], dv_tex[6], dv_conf[6][5:0]};
            out_refined      <= dv_en[6];
            out_tex_ok       <= dv_tex[6];
            out_curv_ok      <= dv_en[6];
            out_border       <= dv_brd[6];
            out_rect_invalid <= dv_rinv[6];
            if (dv_en[6]) begin
                if (dv_neg[6])
                    out_disp_q6 <= {2'd0, dv_d[6], 6'd0} - {10'd0, dv_quot[6]};
                else
                    out_disp_q6 <= {2'd0, dv_d[6], 6'd0} + {10'd0, dv_quot[6]};
            end else begin
                out_disp_q6 <= dv_q[6];
            end
        end
    end
endmodule
