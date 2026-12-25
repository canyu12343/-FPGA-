// =============================================================================
// sgm_5path_omni.v — OmniStereo-PG200 (v2 硅片 100% 同步 BRAM + 6-bit 跨行压缩版)
//                    (0° + 180° + 45° + 90° + 135°, 100% 1 pixel/clock 稳态!)
//
// 硅片可实现性核心升级 (彻底根除 PDS Place-2019 LUTM 超限与 27,066 条 Adm-4096):
//   1) 100% 严格同步 1R1W BRAM 读 (ul_row/u_row/ur_row/prev_luma/fwd_buf/out_buf),
//      分布式 RAM (LUTM) 从 29,532 骤降至 ~0!
//   2) 数学等价 6-bit 跨行状态压缩: R[d] = min(44, L[d] - min(L)),
//      因 P2_eff <= 44, 截断部分永不改变下步最小值 -> 删掉全部 3 份边车行最小 BRAM,
//      且跨行步进免去 p_min 减法, 与 Python 黄金模型严格 0 error 等价!
//   3) ul_prev_hold 寄存移位机制: 即使 in_valid 存在任意随机气泡也绝对无读写冲突!
// =============================================================================
module sgm_5path_omni #(
    parameter IMG_W   = 640,
    parameter IMG_H   = 480,
    parameter DMAX    = 128,
    parameter P1      = 8,
    parameter P2_BASE = 44,
    parameter P2_MIN  = 12
)(
    input  wire                   clk,
    input  wire                   rst_n,

    input  wire                   in_valid,
    input  wire                   in_sof,
    input  wire                   in_eol,
    input  wire [7:0]             in_luma,
    input  wire [DMAX*6-1:0]      in_cost_vec,

    output reg                    out_valid,
    output reg                    out_sof,
    output reg                    out_eol,
    output reg  [7:0]             out_luma,
    output reg  [DMAX*10-1:0]     out_s_vec
);
    localparam PW = 7; // 水平/当前完整路径位宽 (0..127)
    localparam RW = 6; // 跨行归一化截断状态位宽 R[d] = min(44, L[d] - min L) ∈ [0..44]

    // 平衡二叉树求 7-bit DMAX 向量最小值
    function [PW-1:0] min_vec_tree;
        input [DMAX*PW-1:0] vec;
        reg [PW-1:0] lvl [0:127];
        integer i, stride;
        begin
            for (i = 0; i < 128; i = i + 1) begin
                if (i < DMAX) lvl[i] = vec[i*PW +: PW];
                else          lvl[i] = {PW{1'b1}};
            end
            for (stride = 64; stride >= 1; stride = stride >> 1) begin
                for (i = 0; i < stride; i = i + 1) begin
                    if (lvl[i + stride] < lvl[i])
                        lvl[i] = lvl[i + stride];
                end
            end
            min_vec_tree = lvl[0];
        end
    endfunction

    // 将 7-bit 路径向量归一化并截断至 6-bit 跨行状态 R[d] = min(P2_BASE, L[d] - min(L))
    function [DMAX*RW-1:0] path7_to_rel6;
        input [DMAX*PW-1:0] vec;
        reg [PW-1:0] vmin, diff;
        integer d;
        begin
            vmin = min_vec_tree(vec);
            for (d = 0; d < DMAX; d = d + 1) begin
                diff = vec[d*PW +: PW] - vmin;
                path7_to_rel6[d*RW +: RW] = (diff > P2_BASE[PW-1:0]) ? P2_BASE[RW-1:0] : diff[RW-1:0];
            end
        end
    endfunction

    // 跨行 6-bit 相对状态 SGM 步进 (免 p_min 减法, 与精确 7-bit 递推数学 100% 等价!)
    function [DMAX*PW-1:0] sgm_step_rel6;
        input [DMAX*6-1:0]  cost_v;
        input [DMAX*RW-1:0] rel_v;
        input [6:0]         p2_eff;
        integer d;
        reg [7:0] cand0, cand1, cand2, cand3, best, upd;
        reg [7:0] cv_d;
        begin
            cand3 = {1'b0, p2_eff};
            for (d = 0; d < DMAX; d = d + 1) begin
                cv_d  = {2'b00, cost_v[d*6 +: 6]};
                cand0 = {2'b00, rel_v[d*RW +: RW]};
                cand1 = (d > 0)        ? ({2'b00, rel_v[(d-1)*RW +: RW]} + P1[7:0]) : 8'd255;
                cand2 = (d < DMAX - 1) ? ({2'b00, rel_v[(d+1)*RW +: RW]} + P1[7:0]) : 8'd255;
                best  = (cand0 < cand1) ? cand0 : cand1;
                if (cand2 < best) best = cand2;
                if (cand3 < best) best = cand3;
                upd = cv_d + best;
                sgm_step_rel6[d*PW +: PW] = (upd > 8'd127) ? 7'd127 : upd[PW-1:0];
            end
        end
    endfunction

    // 水平 0°/180° 7-bit 递推步进 (p_min 已提前寄存)
    function [DMAX*PW-1:0] sgm_step_premin;
        input [DMAX*6-1:0]  cost_v;
        input [DMAX*PW-1:0] prev_v;
        input [PW-1:0]      p_min;
        input [6:0]         p2_eff;
        integer d;
        reg [8:0] cand0, cand1, cand2, cand3, best, upd;
        reg [6:0] cv_d;
        begin
            cand3 = {2'b00, p_min} + {2'b00, p2_eff};
            for (d = 0; d < DMAX; d = d + 1) begin
                cv_d  = {1'b0, cost_v[d*6 +: 6]};
                cand0 = {2'b00, prev_v[d*PW +: PW]};
                cand1 = (d > 0)        ? ({2'b00, prev_v[(d-1)*PW +: PW]} + P1[8:0]) : 9'd511;
                cand2 = (d < DMAX - 1) ? ({2'b00, prev_v[(d+1)*PW +: PW]} + P1[8:0]) : 9'd511;
                best  = (cand0 < cand1) ? cand0 : cand1;
                if (cand2 < best) best = cand2;
                if (cand3 < best) best = cand3;
                upd = {2'b00, cv_d} + best - {2'b00, p_min};
                sgm_step_premin[d*PW +: PW] = (upd > 9'd127) ? 7'd127 : upd[PW-1:0];
            end
        end
    endfunction

    function [DMAX*PW-1:0] cost6_to_path7;
        input [DMAX*6-1:0] cost_v;
        integer d;
        begin
            for (d = 0; d < DMAX; d = d + 1)
                cost6_to_path7[d*PW +: PW] = {1'b0, cost_v[d*6 +: 6]};
        end
    endfunction

    function [6:0] calc_p2_7b;
        input [7:0] c_i;
        input [7:0] p_i;
        reg [7:0] grad;
        reg [6:0] grad_half, diff;
        begin
            grad      = (c_i >= p_i) ? (c_i - p_i) : (p_i - c_i);
            grad_half = grad[7:1];
            if (grad_half >= P2_BASE[6:0])
                calc_p2_7b = P2_MIN[6:0];
            else begin
                diff = P2_BASE[6:0] - grad_half;
                calc_p2_7b = (diff < P2_MIN[6:0]) ? P2_MIN[6:0] : diff;
            end
        end
    endfunction

    // =========================================================================
    // Stage 0: 同步 1R1W 预取跨行 6-bit 压缩状态与上一行亮度 (零异步 BRAM 读!)
    // =========================================================================
    reg [11:0] cur_x, cur_y;
    wire [11:0] x_eff = (in_valid && in_sof) ? 12'd0 : cur_x;
    wire [11:0] y_eff = (in_valid && in_sof) ? 12'd0 : cur_y;
    wire [11:0] x_p1  = (x_eff < IMG_W - 1) ? (x_eff + 12'd1) : 12'd0;

    (* syn_ramstyle = "block_ram" *) reg [7:0]         prev_luma_u  [0:IMG_W-1];
    (* syn_ramstyle = "block_ram" *) reg [7:0]         prev_luma_ur [0:IMG_W-1];
    (* syn_ramstyle = "block_ram" *) reg [DMAX*RW-1:0] ul_row       [0:IMG_W-1];
    (* syn_ramstyle = "block_ram" *) reg [DMAX*RW-1:0] u_row        [0:IMG_W-1];
    (* syn_ramstyle = "block_ram" *) reg [DMAX*RW-1:0] ur_row       [0:IMG_W-1];

    reg               p0_v;
    reg [11:0]        p0_x, p0_y;
    reg [7:0]         p0_luma;
    reg [DMAX*6-1:0]  p0_cost;
    reg [DMAX*RW-1:0] ul_rd_r, u_rd_r, ur_rd_r;
    reg [7:0]         u_lum_r, ur_lum_r;

    // Stage 1: 使用已同步寄存的上一行数据执行 4 路径步进
    reg [7:0]         prev_pix_luma, ul_lum_hold;
    reg [DMAX*PW-1:0] l_prev_vec;
    reg [PW-1:0]      l_min_reg;
    reg [DMAX*RW-1:0] ul_prev_hold;

    wire [DMAX*RW-1:0] ul_prev_eff = (p0_x > 12'd0) ? ul_prev_hold : {DMAX*RW{1'b0}};
    wire [7:0]         ul_lum_eff  = (p0_x > 12'd0) ? ul_lum_hold  : 8'd0;
    wire [7:0]         ur_lum_eff  = (p0_x < IMG_W - 1) ? ur_lum_r : 8'd0;

    wire [6:0] p2_l  = calc_p2_7b(p0_luma, prev_pix_luma);
    wire [6:0] p2_ul = calc_p2_7b(p0_luma, ul_lum_eff);
    wire [6:0] p2_u  = calc_p2_7b(p0_luma, u_lum_r);
    wire [6:0] p2_ur = calc_p2_7b(p0_luma, ur_lum_eff);

    wire [DMAX*PW-1:0] cur_l_w  = (p0_x == 12'd0)                  ? cost6_to_path7(p0_cost) : sgm_step_premin(p0_cost, l_prev_vec, l_min_reg, p2_l);
    wire [DMAX*PW-1:0] cur_ul_w = (p0_y == 12'd0 || p0_x == 12'd0) ? cost6_to_path7(p0_cost) : sgm_step_rel6(p0_cost, ul_prev_eff, p2_ul);
    wire [DMAX*PW-1:0] cur_u_w  = (p0_y == 12'd0)                  ? cost6_to_path7(p0_cost) : sgm_step_rel6(p0_cost, u_rd_r,      p2_u);
    wire [DMAX*PW-1:0] cur_ur_w = (p0_y == 12'd0 || p0_x == IMG_W-1)? cost6_to_path7(p0_cost): sgm_step_rel6(p0_cost, ur_rd_r,     p2_ur);

    reg               s1_v;
    reg [11:0]        s1_x, s1_y;
    reg [7:0]         s1_luma;
    reg [DMAX*6-1:0]  s1_cost;
    reg [DMAX*PW-1:0] s1_l_vec, s1_ul_vec, s1_u_vec, s1_ur_vec;

    always @(posedge clk) begin
        if (!rst_n) begin
            cur_x <= 12'd0; cur_y <= 12'd0;
            p0_v <= 1'b0; p0_x <= 12'd0; p0_y <= 12'd0; p0_luma <= 8'd0; p0_cost <= {DMAX*6{1'b0}};
            ul_rd_r <= {DMAX*RW{1'b0}}; u_rd_r <= {DMAX*RW{1'b0}}; ur_rd_r <= {DMAX*RW{1'b0}};
            u_lum_r <= 8'd0; ur_lum_r <= 8'd0;
            prev_pix_luma <= 8'd0; ul_lum_hold <= 8'd0;
            l_prev_vec <= {DMAX*PW{1'b0}}; l_min_reg <= {PW{1'b0}}; ul_prev_hold <= {DMAX*RW{1'b0}};
            s1_v <= 1'b0; s1_x <= 12'd0; s1_y <= 12'd0; s1_luma <= 8'd0;
            s1_cost <= {DMAX*6{1'b0}};
            s1_l_vec <= {DMAX*PW{1'b0}}; s1_ul_vec <= {DMAX*PW{1'b0}};
            s1_u_vec <= {DMAX*PW{1'b0}}; s1_ur_vec <= {DMAX*PW{1'b0}};
        end else begin
            // Stage 0: 同步读 BRAM
            p0_v <= in_valid;
            if (in_valid) begin
                p0_x     <= x_eff;
                p0_y     <= y_eff;
                p0_luma  <= in_luma;
                p0_cost  <= in_cost_vec;
                ul_rd_r  <= ul_row[x_eff];
                u_rd_r   <= u_row[x_eff];
                ur_rd_r  <= ur_row[x_p1];
                u_lum_r  <= prev_luma_u[x_eff];
                ur_lum_r <= prev_luma_ur[x_p1];
                if (x_eff == IMG_W - 1) begin
                    cur_x <= 12'd0;
                    cur_y <= (y_eff == IMG_H - 1) ? 12'd0 : (y_eff + 12'd1);
                end else begin
                    cur_x <= x_eff + 12'd1;
                    cur_y <= y_eff;
                end
            end

            // Stage 1: 4 路径步进并移位保存 ul_prev_hold (对任意气泡免疫!)
            s1_v <= p0_v;
            if (p0_v) begin
                ul_prev_hold  <= ul_rd_r;
                ul_lum_hold   <= u_lum_r;
                prev_pix_luma <= p0_luma;
                l_prev_vec    <= cur_l_w;
                l_min_reg     <= min_vec_tree(cur_l_w);

                s1_x      <= p0_x;
                s1_y      <= p0_y;
                s1_luma   <= p0_luma;
                s1_cost   <= p0_cost;
                s1_l_vec  <= cur_l_w;
                s1_ul_vec <= cur_ul_w;
                s1_u_vec  <= cur_u_w;
                s1_ur_vec <= cur_ur_w;
            end
        end
    end

    // =========================================================================
    // Stage 2: 写回 6-bit 压缩跨行 BRAM + 写入单行双乒乓同步 fwd_buf
    // =========================================================================
    localparam FWD_W = DMAX * 6 + DMAX * 9 + 8;
    localparam OUT_W = DMAX * 10 + 8;

    (* syn_ramstyle = "block_ram" *) reg [FWD_W-1:0] fwd_buf [0:2*IMG_W-1];
    (* syn_ramstyle = "block_ram" *) reg [OUT_W-1:0] out_buf [0:2*IMG_W-1];

    reg wr_bank;
    wire [12:0] fwd_wr_addr = wr_bank ? ({1'b0, s1_x} + IMG_W[12:0]) : {1'b0, s1_x};

    reg [DMAX*9-1:0] s4_comb;
    integer d_s4;
    reg [8:0] sa_w, sb_w;
    always @(*) begin
        for (d_s4 = 0; d_s4 < DMAX; d_s4 = d_s4 + 1) begin
            sa_w = {2'b00, s1_l_vec[d_s4*PW +: PW]} + {2'b00, s1_ul_vec[d_s4*PW +: PW]};
            sb_w = {2'b00, s1_u_vec[d_s4*PW +: PW]} + {2'b00, s1_ur_vec[d_s4*PW +: PW]};
            s4_comb[d_s4*9 +: 9] = sa_w + sb_w;
        end
    end

    // =========================================================================
    // Stage 3: 第 5 路径 180° 右->左反向扫描 (1 拍同步读 fwd_buf -> 计算写入 out_buf)
    // =========================================================================
    reg        bwd_act, bwd_src_bank, bwd_dst_bank;
    reg [11:0] bwd_x, bwd_y;
    reg        bwd_pend, bwd_pend_bank;
    reg [11:0] bwd_pend_y;

    reg               b1_v, b1_dst_bank;
    reg [11:0]        b1_x, b1_y;
    reg [FWD_W-1:0]   b1_entry;
    reg [7:0]         bwd_prev_luma;
    reg [DMAX*PW-1:0] r_prev_vec;
    reg [PW-1:0]      r_min_reg;

    // Stage 4: 正向输出 (1 拍同步读 out_buf -> 输出)
    reg        out_act, out_src_bank;
    reg [11:0] out_x, out_y;
    reg        out_pend, out_pend_bank;
    reg [11:0] out_pend_y;

    reg             o1_v;
    reg [11:0]      o1_x, o1_y;
    reg [OUT_W-1:0] o1_entry;

    wire fwd_row_done = s1_v && (s1_x == IMG_W - 1);
    wire bwd_row_done = b1_v && (b1_x == 12'd0);

    wire [12:0] fwd_rd_addr = bwd_src_bank ? ({1'b0, bwd_x} + IMG_W[12:0]) : {1'b0, bwd_x};
    wire [12:0] out_wr_addr = b1_dst_bank  ? ({1'b0, b1_x}  + IMG_W[12:0]) : {1'b0, b1_x};
    wire [12:0] out_rd_addr = out_src_bank ? ({1'b0, out_x} + IMG_W[12:0]) : {1'b0, out_x};

    wire [DMAX*6-1:0] f_cost6  = b1_entry[FWD_W-1 : DMAX*9 + 8];
    wire [DMAX*9-1:0] f_s4_vec = b1_entry[DMAX*9 + 7 : 8];
    wire [7:0]        f_luma   = b1_entry[7:0];

    wire [6:0]         p2_r    = calc_p2_7b(f_luma, bwd_prev_luma);
    wire [DMAX*PW-1:0] cur_r_w = (b1_x == IMG_W - 1) ? cost6_to_path7(f_cost6) :
                                 sgm_step_premin(f_cost6, r_prev_vec, r_min_reg, p2_r);

    reg [DMAX*10-1:0] s5_comb;
    integer d_s5;
    always @(*) begin
        for (d_s5 = 0; d_s5 < DMAX; d_s5 = d_s5 + 1)
            s5_comb[d_s5*10 +: 10] = {1'b0, f_s4_vec[d_s5*9 +: 9]} + {3'b000, cur_r_w[d_s5*PW +: PW]};
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            wr_bank <= 1'b0;
            bwd_act <= 1'b0; bwd_src_bank <= 1'b0; bwd_dst_bank <= 1'b0;
            bwd_x <= 12'd0; bwd_y <= 12'd0;
            bwd_pend <= 1'b0; bwd_pend_bank <= 1'b0; bwd_pend_y <= 12'd0;
            b1_v <= 1'b0; b1_dst_bank <= 1'b0; b1_x <= 12'd0; b1_y <= 12'd0;
            b1_entry <= {FWD_W{1'b0}};
            bwd_prev_luma <= 8'd0; r_prev_vec <= {DMAX*PW{1'b0}}; r_min_reg <= {PW{1'b0}};
            out_act <= 1'b0; out_src_bank <= 1'b0; out_x <= 12'd0; out_y <= 12'd0;
            out_pend <= 1'b0; out_pend_bank <= 1'b0; out_pend_y <= 12'd0;
            o1_v <= 1'b0; o1_x <= 12'd0; o1_y <= 12'd0; o1_entry <= {OUT_W{1'b0}};
            out_valid <= 1'b0; out_sof <= 1'b0; out_eol <= 1'b0;
            out_luma <= 8'd0; out_s_vec <= {DMAX*10{1'b0}};
        end else begin
            // Stage 2: 写回 6-bit 压缩跨行 BRAM + 写入 fwd_buf
            if (s1_v) begin
                prev_luma_u[s1_x]    <= s1_luma;
                prev_luma_ur[s1_x]   <= s1_luma;
                ul_row[s1_x]         <= path7_to_rel6(s1_ul_vec);
                u_row[s1_x]          <= path7_to_rel6(s1_u_vec);
                ur_row[s1_x]         <= path7_to_rel6(s1_ur_vec);
                fwd_buf[fwd_wr_addr] <= {s1_cost, s4_comb, s1_luma};
                if (s1_x == IMG_W - 1)
                    wr_bank <= ~wr_bank;
            end

            // Stage 3A: 反向地址发生器 + 同步读 fwd_buf -> b1
            b1_v <= bwd_act;
            if (bwd_act) begin
                b1_entry    <= fwd_buf[fwd_rd_addr];
                b1_x        <= bwd_x;
                b1_y        <= bwd_y;
                b1_dst_bank <= bwd_dst_bank;
                if (bwd_x == 12'd0) begin
                    bwd_dst_bank <= ~bwd_dst_bank;
                    if (bwd_pend) begin
                        bwd_src_bank <= bwd_pend_bank;
                        bwd_y        <= bwd_pend_y;
                        bwd_x        <= IMG_W[11:0] - 12'd1;
                        bwd_pend     <= fwd_row_done;
                        if (fwd_row_done) begin
                            bwd_pend_bank <= wr_bank;
                            bwd_pend_y    <= s1_y;
                        end
                    end else if (fwd_row_done) begin
                        bwd_src_bank <= wr_bank;
                        bwd_y        <= s1_y;
                        bwd_x        <= IMG_W[11:0] - 12'd1;
                    end else begin
                        bwd_act <= 1'b0;
                    end
                end else begin
                    bwd_x <= bwd_x - 12'd1;
                    if (fwd_row_done) begin
                        bwd_pend      <= 1'b1;
                        bwd_pend_bank <= wr_bank;
                        bwd_pend_y    <= s1_y;
                    end
                end
            end else begin
                if (bwd_pend) begin
                    bwd_act      <= 1'b1;
                    bwd_src_bank <= bwd_pend_bank;
                    bwd_y        <= bwd_pend_y;
                    bwd_x        <= IMG_W[11:0] - 12'd1;
                    bwd_pend     <= fwd_row_done;
                    if (fwd_row_done) begin
                        bwd_pend_bank <= wr_bank;
                        bwd_pend_y    <= s1_y;
                    end
                end else if (fwd_row_done) begin
                    bwd_act      <= 1'b1;
                    bwd_src_bank <= wr_bank;
                    bwd_y        <= s1_y;
                    bwd_x        <= IMG_W[11:0] - 12'd1;
                end
            end

            // Stage 3B: b1 执行 180° 步进并写入 out_buf
            if (b1_v) begin
                out_buf[out_wr_addr] <= {s5_comb, f_luma};
                r_prev_vec           <= cur_r_w;
                r_min_reg            <= min_vec_tree(cur_r_w);
                bwd_prev_luma        <= f_luma;
            end

            // Stage 4A: 正向地址发生器 + 同步读 out_buf -> o1
            o1_v <= out_act;
            if (out_act) begin
                o1_entry <= out_buf[out_rd_addr];
                o1_x     <= out_x;
                o1_y     <= out_y;
                if (out_x == IMG_W - 1) begin
                    if (out_pend) begin
                        out_src_bank <= out_pend_bank;
                        out_y        <= out_pend_y;
                        out_x        <= 12'd0;
                        out_pend     <= bwd_row_done;
                        if (bwd_row_done) begin
                            out_pend_bank <= b1_dst_bank;
                            out_pend_y    <= b1_y;
                        end
                    end else if (bwd_row_done) begin
                        out_src_bank <= b1_dst_bank;
                        out_y        <= b1_y;
                        out_x        <= 12'd0;
                    end else begin
                        out_act <= 1'b0;
                    end
                end else begin
                    out_x <= out_x + 12'd1;
                    if (bwd_row_done) begin
                        out_pend      <= 1'b1;
                        out_pend_bank <= b1_dst_bank;
                        out_pend_y    <= b1_y;
                    end
                end
            end else begin
                if (out_pend) begin
                    out_act      <= 1'b1;
                    out_src_bank <= out_pend_bank;
                    out_y        <= out_pend_y;
                    out_x        <= 12'd0;
                    out_pend     <= bwd_row_done;
                    if (bwd_row_done) begin
                        out_pend_bank <= b1_dst_bank;
                        out_pend_y    <= b1_y;
                    end
                end else if (bwd_row_done) begin
                    out_act      <= 1'b1;
                    out_src_bank <= b1_dst_bank;
                    out_y        <= b1_y;
                    out_x        <= 12'd0;
                end
            end

            // Stage 4B: 输出寄存级
            out_valid <= o1_v;
            if (o1_v) begin
                out_sof   <= (o1_x == 12'd0) && (o1_y == 12'd0);
                out_eol   <= (o1_x == IMG_W - 1);
                out_s_vec <= o1_entry[OUT_W-1 : 8];
                out_luma  <= o1_entry[7:0];
            end else begin
                out_sof <= 1'b0;
                out_eol <= 1'b0;
            end
        end
    end
endmodule
