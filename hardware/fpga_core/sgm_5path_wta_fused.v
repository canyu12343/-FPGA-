// =============================================================================
// sgm_5path_wta_fused.v — OmniStereo-PG200 v3 终极硅片架构:
//   双向 5 路径 6-bit 跨行压缩 SGM + 180° 反扫融合左右 WTA + 无除法等角 1/16 亚像素 + LRC + 5x5 修剪中值
//
// 相对 v2 的革命性硅片突破 (落实架构审查 P0-1 全部两项可证明容量优化):
//   1) 彻底删除宽达 (DMAX*10+8) bit 的双银行 out_buf!
//      在 180° 右->左反扫过程中直接并行执行:
//        - 左目 WTA (10-bit 平衡树, 同价严格取小 d)
//        - 右目反向对角线 WTA: Q[d] = lexmin((S5(x,d), d), Q_prev[d+1]), 丢弃 d > x -> Q[0] 即右目 WTA!
//        - 非相邻次小独特性校验 + 无除法等角 1/16 亚像素插值
//      行反转缓存从 648b/1288b 骤降至 33b (l_rec_buf) + 8b (r_disp_buf):
//        - VGA D64 节省 ~36 块 DRM36K; 720p D128 节省 ~89.4 块 DRM36K!
//        - 同时彻底删除 subpixel_lrc_med_omni 中的 DMAX 级对角移位寄存器阵!
//   2) 100% 同步 1R1W BRAM (0 Adm-4096, 0 LUTM 分布式 RAM 爆炸) + 6-bit 跨行压缩 R[d]=min(44, L[d]-min L)
//   3) 与 sim_python/stereo_golden.py::omnistereo_pg200_fixed 严格逐比特 0-error 数学等价!
//   4) 同步输出 raw_invalid_cnt 与 med_invalid_cnt 两级真实无效率计数器 (绝不与补洞率混淆!)
// =============================================================================
module sgm_5path_wta_fused #(
    parameter IMG_W        = 640,
    parameter IMG_H        = 480,
    parameter DMAX         = 64,
    parameter P1           = 8,
    parameter P2_BASE      = 44,
    parameter P2_MIN       = 12,
    parameter LRC_THRESH   = 1,
    parameter UNIQ_MARGIN  = 4,
    parameter FRAC         = 4,   // 4=Q4 (v4 compat), 6=Q6 (v5 high-precision!)
    parameter USE_SWAP_BUF = 0,   // 1=single-line alternating reverse buffer (halves fwd_buf DRM!)
    parameter USE_V5_FB    = 0,   // 1=clustered 12x8 sgm_feedback_v5 (100+ MHz Slow Corner!)
    parameter USE_V6_FB    = 0,   // 1=v6 P1 pre-computed 12-cluster P2 + sgm_feedback_v6 (cuts seed3!)
    parameter FB_MODE_II2  = 0,   // 1=true 2-cycle H0+H1 (II=2), 0=parallel h||m (II=1)
    parameter STRICT_C63   = 1,   // 1=v6 P0: forbid C=63 invalid lanes from winning WTA/second/subpixel
    parameter LOCAL_CURVE_V9 = 0  // Optional B2m distributed neighbour selection. Same latency.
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
    output reg  [15:0]            out_raw_q4,
    output reg  [15:0]            out_disp_q4,
    output reg  [19:0]            out_raw_invalid_cnt,
    output reg  [19:0]            out_invalid_cnt,
    output reg  [7:0]             out_conf,
    output reg                    out_raw_ok,
    output reg                    out_med_ok,
    output reg                    out_filled,
    output wire                   out_swap_busy
);
    localparam PW = 7; // 水平/当前完整路径位宽 (0..127)
    localparam RW = 6; // 跨行归一化截断状态位宽 R[d] = min(44, L[d] - min L) ∈ [0..44]
    localparam [15:0] INVALID_Q4 = 16'hFFFF;

    localparam integer N_GRP8 = (DMAX + 7) / 8;

    function [PW-1:0] min4_7b;
        input [PW-1:0] a, b, c, d;
        reg ab, ac, ad, bc, bd, cd;
        begin
            ab = (a <= b); ac = (a <= c); ad = (a <= d);
            bc = (b <= c); bd = (b <= d); cd = (c <= d);
            if      (ab && ac && ad)  min4_7b = a;
            else if (!ab && bc && bd) min4_7b = b;
            else if (!ac && !bc && cd) min4_7b = c;
            else                      min4_7b = d;
        end
    endfunction

    // Stage W0 helper: 12 parallel 8-way mins (only 2 levels: min4 + min2!)
    function [N_GRP8*PW-1:0] vec_grp8_min7;
        input [DMAX*PW-1:0] vec;
        integer g, b;
        reg [PW-1:0] m0, m1, x0, x1, x2, x3;
        begin
            for (g = 0; g < N_GRP8; g = g + 1) begin
                b = g * 8;
                x0 = (b+0 < DMAX) ? vec[(b+0)*PW +: PW] : 7'd127;
                x1 = (b+1 < DMAX) ? vec[(b+1)*PW +: PW] : 7'd127;
                x2 = (b+2 < DMAX) ? vec[(b+2)*PW +: PW] : 7'd127;
                x3 = (b+3 < DMAX) ? vec[(b+3)*PW +: PW] : 7'd127;
                m0 = min4_7b(x0, x1, x2, x3);
                x0 = (b+4 < DMAX) ? vec[(b+4)*PW +: PW] : 7'd127;
                x1 = (b+5 < DMAX) ? vec[(b+5)*PW +: PW] : 7'd127;
                x2 = (b+6 < DMAX) ? vec[(b+6)*PW +: PW] : 7'd127;
                x3 = (b+7 < DMAX) ? vec[(b+7)*PW +: PW] : 7'd127;
                m1 = min4_7b(x0, x1, x2, x3);
                vec_grp8_min7[g*PW +: PW] = (m0 < m1) ? m0 : m1;
            end
        end
    endfunction

    // Stage W1 helper: 16->4->1 min (2 levels!) + subtract/clamp to 6-bit rel6
    function [DMAX*RW-1:0] path7_to_rel6_pregrp;
        input [DMAX*PW-1:0]   vec;
        input [N_GRP8*PW-1:0] gmins;
        reg [PW-1:0] s1 [0:3];
        reg [PW-1:0] x0, x1, x2, x3, vmin, diff;
        integer i, b, d;
        begin
            for (i = 0; i < 4; i = i + 1) begin
                b = i * 4;
                x0 = (b+0 < N_GRP8) ? gmins[(b+0)*PW +: PW] : 7'd127;
                x1 = (b+1 < N_GRP8) ? gmins[(b+1)*PW +: PW] : 7'd127;
                x2 = (b+2 < N_GRP8) ? gmins[(b+2)*PW +: PW] : 7'd127;
                x3 = (b+3 < N_GRP8) ? gmins[(b+3)*PW +: PW] : 7'd127;
                s1[i] = min4_7b(x0, x1, x2, x3);
            end
            vmin = min4_7b(s1[0], s1[1], s1[2], s1[3]);
            for (d = 0; d < DMAX; d = d + 1) begin
                diff = vec[d*PW +: PW] - vmin;
                path7_to_rel6_pregrp[d*RW +: RW] = (diff > P2_BASE[PW-1:0]) ? P2_BASE[RW-1:0] : diff[RW-1:0];
            end
        end
    endfunction

    // 18-bit WTA tournament helper ({cost[9:0], d[7:0]}, tie -> lower d!)
    function [17:0] wta_min2;
        input [17:0] a, b;
        begin
            wta_min2 = (a <= b) ? a : b;
        end
    endfunction

    function [17:0] wta_min4;
        input [17:0] a, b, c, d;
        reg ab, ac, ad, bc, bd, cd;
        begin
            ab = (a <= b); ac = (a <= c); ad = (a <= d);
            bc = (b <= c); bd = (b <= d); cd = (c <= d);
            if      (ab && ac && ad)  wta_min4 = a;
            else if (!ab && bc && bd) wta_min4 = b;
            else if (!ac && !bc && cd) wta_min4 = c;
            else                      wta_min4 = d;
        end
    endfunction

    function [N_GRP8*18-1:0] wta_grp8_10b_masked;
        input [DMAX*10-1:0] vec;
        input [DMAX-1:0]    lmask;
        integer g, b;
        reg [17:0] m0, m1, x0, x1, x2, x3;
        begin
            for (g = 0; g < N_GRP8; g = g + 1) begin
                b = g * 8;
                x0 = ((b+0 < DMAX) && lmask[b+0]) ? {vec[(b+0)*10 +: 10], b[7:0]}             : {10'd1023, 8'd255};
                x1 = ((b+1 < DMAX) && lmask[b+1]) ? {vec[(b+1)*10 +: 10], b[7:0] + 8'd1}      : {10'd1023, 8'd255};
                x2 = ((b+2 < DMAX) && lmask[b+2]) ? {vec[(b+2)*10 +: 10], b[7:0] + 8'd2}      : {10'd1023, 8'd255};
                x3 = ((b+3 < DMAX) && lmask[b+3]) ? {vec[(b+3)*10 +: 10], b[7:0] + 8'd3}      : {10'd1023, 8'd255};
                m0 = wta_min4(x0, x1, x2, x3);
                x0 = ((b+4 < DMAX) && lmask[b+4]) ? {vec[(b+4)*10 +: 10], b[7:0] + 8'd4}      : {10'd1023, 8'd255};
                x1 = ((b+5 < DMAX) && lmask[b+5]) ? {vec[(b+5)*10 +: 10], b[7:0] + 8'd5}      : {10'd1023, 8'd255};
                x2 = ((b+6 < DMAX) && lmask[b+6]) ? {vec[(b+6)*10 +: 10], b[7:0] + 8'd6}      : {10'd1023, 8'd255};
                x3 = ((b+7 < DMAX) && lmask[b+7]) ? {vec[(b+7)*10 +: 10], b[7:0] + 8'd7}      : {10'd1023, 8'd255};
                m1 = wta_min4(x0, x1, x2, x3);
                wta_grp8_10b_masked[g*18 +: 18] = wta_min2(m0, m1);
            end
        end
    endfunction

    function [17:0] wta_final_from_grp8;
        input [N_GRP8*18-1:0] gvec;
        reg [17:0] s1 [0:3];
        reg [17:0] x0, x1, x2, x3;
        integer i, b;
        begin
            for (i = 0; i < 4; i = i + 1) begin
                b = i * 4;
                x0 = (b+0 < N_GRP8) ? gvec[(b+0)*18 +: 18] : {10'd1023, 8'd255};
                x1 = (b+1 < N_GRP8) ? gvec[(b+1)*18 +: 18] : {10'd1023, 8'd255};
                x2 = (b+2 < N_GRP8) ? gvec[(b+2)*18 +: 18] : {10'd1023, 8'd255};
                x3 = (b+3 < N_GRP8) ? gvec[(b+3)*18 +: 18] : {10'd1023, 8'd255};
                s1[i] = wta_min4(x0, x1, x2, x3);
            end
            wta_final_from_grp8 = wta_min4(s1[0], s1[1], s1[2], s1[3]);
        end
    endfunction

    function [9:0] min4_10b;
        input [9:0] a, b, c, d;
        reg ab, ac, ad, bc, bd, cd;
        begin
            ab = (a <= b); ac = (a <= c); ad = (a <= d);
            bc = (b <= c); bd = (b <= d); cd = (c <= d);
            if      (ab && ac && ad)  min4_10b = a;
            else if (!ab && bc && bd) min4_10b = b;
            else if (!ac && !bc && cd) min4_10b = c;
            else                      min4_10b = d;
        end
    endfunction

    function [N_GRP8*10-1:0] sec_non_adj_grp8_10b_masked;
        input [DMAX*10-1:0] vec;
        input [DMAX-1:0]    lmask;
        input [7:0]         bd;
        integer g, b;
        reg [9:0] m0, m1, x0, x1, x2, x3;
        begin
            for (g = 0; g < N_GRP8; g = g + 1) begin
                b = g * 8;
                x0 = ((b+0) < DMAX && lmask[b+0] && (bd != 8'hFF) && !(((b+0)+1 >= bd) && ((b+0) <= bd+1))) ? vec[(b+0)*10 +: 10] : 10'd1023;
                x1 = ((b+1) < DMAX && lmask[b+1] && (bd != 8'hFF) && !(((b+1)+1 >= bd) && ((b+1) <= bd+1))) ? vec[(b+1)*10 +: 10] : 10'd1023;
                x2 = ((b+2) < DMAX && lmask[b+2] && (bd != 8'hFF) && !(((b+2)+1 >= bd) && ((b+2) <= bd+1))) ? vec[(b+2)*10 +: 10] : 10'd1023;
                x3 = ((b+3) < DMAX && lmask[b+3] && (bd != 8'hFF) && !(((b+3)+1 >= bd) && ((b+3) <= bd+1))) ? vec[(b+3)*10 +: 10] : 10'd1023;
                m0 = min4_10b(x0, x1, x2, x3);
                x0 = ((b+4) < DMAX && lmask[b+4] && (bd != 8'hFF) && !(((b+4)+1 >= bd) && ((b+4) <= bd+1))) ? vec[(b+4)*10 +: 10] : 10'd1023;
                x1 = ((b+5) < DMAX && lmask[b+5] && (bd != 8'hFF) && !(((b+5)+1 >= bd) && ((b+5) <= bd+1))) ? vec[(b+5)*10 +: 10] : 10'd1023;
                x2 = ((b+6) < DMAX && lmask[b+6] && (bd != 8'hFF) && !(((b+6)+1 >= bd) && ((b+6) <= bd+1))) ? vec[(b+6)*10 +: 10] : 10'd1023;
                x3 = ((b+7) < DMAX && lmask[b+7] && (bd != 8'hFF) && !(((b+7)+1 >= bd) && ((b+7) <= bd+1))) ? vec[(b+7)*10 +: 10] : 10'd1023;
                m1 = min4_10b(x0, x1, x2, x3);
                sec_non_adj_grp8_10b_masked[g*10 +: 10] = (m0 < m1) ? m0 : m1;
            end
        end
    endfunction

    function [9:0] sec_final_from_grp8;
        input [N_GRP8*10-1:0] gvec;
        reg [9:0] s1 [0:3];
        reg [9:0] x0, x1, x2, x3;
        integer i, b;
        begin
            for (i = 0; i < 4; i = i + 1) begin
                b = i * 4;
                x0 = (b+0 < N_GRP8) ? gvec[(b+0)*10 +: 10] : 10'd1023;
                x1 = (b+1 < N_GRP8) ? gvec[(b+1)*10 +: 10] : 10'd1023;
                x2 = (b+2 < N_GRP8) ? gvec[(b+2)*10 +: 10] : 10'd1023;
                x3 = (b+3 < N_GRP8) ? gvec[(b+3)*10 +: 10] : 10'd1023;
                s1[i] = min4_10b(x0, x1, x2, x3);
            end
            sec_final_from_grp8 = min4_10b(s1[0], s1[1], s1[2], s1[3]);
        end
    endfunction

    // -------------------------------------------------------------------------
    // 公共组合纯函数 (平衡二叉树, 纯 Verilog-2001)
    // -------------------------------------------------------------------------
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

    function [DMAX*PW-1:0] sgm_step_rel6;
        input [DMAX*6-1:0]  cost_v;
        input [DMAX*RW-1:0] rel_v;
        input [6:0]         p2_eff;
        integer d;
        reg [6:0] cand0, cand1, cand2, cand3, best;
        reg [6:0] cv_d;
        begin
            // Exact u7 proof: rel_v <= 44, rel_v+8 <= 52, p2_eff <= 44 -> best <= 44, cv_d <= 63 -> sum <= 107 < 127!
            cand3 = p2_eff;
            for (d = 0; d < DMAX; d = d + 1) begin
                cv_d  = {1'b0, cost_v[d*6 +: 6]};
                cand0 = {1'b0, rel_v[d*RW +: RW]};
                cand1 = (d > 0)        ? ({1'b0, rel_v[(d-1)*RW +: RW]} + P1[6:0]) : 7'd127;
                cand2 = (d < DMAX - 1) ? ({1'b0, rel_v[(d+1)*RW +: RW]} + P1[6:0]) : 7'd127;
                best  = (cand0 < cand1) ? cand0 : cand1;
                if (cand2 < best) best = cand2;
                if (cand3 < best) best = cand3;
                sgm_step_rel6[d*PW +: PW] = cv_d + best;
            end
        end
    endfunction

    function [DMAX*PW-1:0] sgm_step_premin;
        input [DMAX*6-1:0]  cost_v;
        input [DMAX*PW-1:0] prev_v;
        input [PW-1:0]      p_min;
        input [6:0]         p2_eff;
        integer d;
        reg [6:0] cand0, cand1, cand2, cand3, best, diff_m;
        reg [6:0] cv_d;
        begin
            // Exact u7 proof: prev_v <= 107 -> prev_v+8 <= 115, p_min <= 63 -> p_min+p2_eff <= 107 (all fit in u7!)
            // First subtract p_min (best >= p_min guaranteed -> diff_m in [0..44]), then add C (<= 107 < 127)!
            cand3 = p_min + p2_eff;
            for (d = 0; d < DMAX; d = d + 1) begin
                cv_d  = {1'b0, cost_v[d*6 +: 6]};
                cand0 = prev_v[d*PW +: PW];
                cand1 = (d > 0)        ? (prev_v[(d-1)*PW +: PW] + P1[6:0]) : 7'd127;
                cand2 = (d < DMAX - 1) ? (prev_v[(d+1)*PW +: PW] + P1[6:0]) : 7'd127;
                best  = (cand0 < cand1) ? cand0 : cand1;
                if (cand2 < best) best = cand2;
                if (cand3 < best) best = cand3;
                diff_m = best - p_min;
                sgm_step_premin[d*PW +: PW] = cv_d + diff_m;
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

    function [17:0] wta_min_tree_10b;
        input [DMAX*10-1:0] vec;
        reg [9:0] c_lvl [0:127];
        reg [7:0] d_lvl [0:127];
        integer i, stride;
        begin
            for (i = 0; i < 128; i = i + 1) begin
                if (i < DMAX) begin
                    c_lvl[i] = vec[i*10 +: 10];
                    d_lvl[i] = i[7:0];
                end else begin
                    c_lvl[i] = 10'd1023;
                    d_lvl[i] = 8'd255;
                end
            end
            for (stride = 64; stride >= 1; stride = stride >> 1) begin
                for (i = 0; i < stride; i = i + 1) begin
                    if ((c_lvl[i + stride] < c_lvl[i]) ||
                        ((c_lvl[i + stride] == c_lvl[i]) && (d_lvl[i + stride] < d_lvl[i]))) begin
                        c_lvl[i] = c_lvl[i + stride];
                        d_lvl[i] = d_lvl[i + stride];
                    end
                end
            end
            wta_min_tree_10b = {c_lvl[0], d_lvl[0]};
        end
    endfunction

    function [9:0] second_non_adj_min_10b;
        input [DMAX*10-1:0] vec;
        input [7:0]         bd;
        reg [9:0] c_lvl [0:127];
        integer i, stride;
        begin
            for (i = 0; i < 128; i = i + 1) begin
                if (i < DMAX && !((i + 1 >= bd) && (i <= bd + 1)))
                    c_lvl[i] = vec[i*10 +: 10];
                else
                    c_lvl[i] = 10'd1023;
            end
            for (stride = 64; stride >= 1; stride = stride >> 1) begin
                for (i = 0; i < stride; i = i + 1) begin
                    if (c_lvl[i + stride] < c_lvl[i])
                        c_lvl[i] = c_lvl[i + stride];
                end
            end
            second_non_adj_min_10b = c_lvl[0];
        end
    endfunction

    // =========================================================================
    // Stage 0 & 1: 同步 1R1W 跨行 6-bit 压缩状态预取 + 4 路径正向 SGM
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

    wire [DMAX*PW-1:0] cur_l_w  = (p0_x == 12'd0)                   ? cost6_to_path7(p0_cost) : sgm_step_premin(p0_cost, l_prev_vec, l_min_reg, p2_l);
    wire [DMAX*PW-1:0] cur_ul_w = (p0_y == 12'd0 || p0_x == 12'd0)  ? cost6_to_path7(p0_cost) : sgm_step_rel6(p0_cost, ul_prev_eff, p2_ul);
    wire [DMAX*PW-1:0] cur_u_w  = (p0_y == 12'd0)                   ? cost6_to_path7(p0_cost) : sgm_step_rel6(p0_cost, u_rd_r,      p2_u);
    wire [DMAX*PW-1:0] cur_ur_w = (p0_y == 12'd0 || p0_x == IMG_W-1)? cost6_to_path7(p0_cost) : sgm_step_rel6(p0_cost, ur_rd_r,     p2_ur);

    reg               s1_v;
    reg [11:0]        s1_x, s1_y;
    reg [7:0]         s1_luma;
    reg [DMAX*6-1:0]  s1_cost;
    reg [DMAX*PW-1:0] s1_l_vec, s1_ul_vec, s1_u_vec, s1_ur_vec;

    // ---- v5/v6 P1.3: Optional clustered sgm_feedback_v5 or precomputed-P2 sgm_feedback_v6 ----
    localparam integer FB_ANY = (USE_V5_FB != 0 || USE_V6_FB != 0) ? 1 : 0;
    wire               fb_fwd_v_w, fb_fwd_rdy_u;
    wire [DMAX*PW-1:0] fb_fwd_vec_w;
    reg                fp_v, fp_rs;
    reg [DMAX*6-1:0]   fp_cost;
    (* syn_preserve = 1 *) reg [N_GRP8*7-1:0] fp_p2_rep;
    reg                p0d_v, p0d2_v;
    reg [11:0]         p0d_x, p0d_y, p0d2_x, p0d2_y;
    reg [7:0]          p0d_luma, p0d2_luma;
    reg [DMAX*6-1:0]   p0d_cost, p0d2_cost;
    reg [DMAX*PW-1:0]  p0d_ul_vec, p0d_u_vec, p0d_ur_vec;
    reg [DMAX*PW-1:0]  p0d2_ul_vec, p0d2_u_vec, p0d2_ur_vec;

    generate
        if (USE_V6_FB != 0) begin : gen_fb_fwd_v6
            sgm_feedback_v6 #(
                .DMAX(DMAX), .P1(P1), .P2_BASE(P2_BASE), .P2_MIN(P2_MIN), .MODE_II2(FB_MODE_II2)
            ) u_fb_fwd (
                .clk(clk), .rst_n(rst_n),
                .in_valid(fp_v), .in_row_start(fp_rs),
                .in_p2_rep(fp_p2_rep), .in_cost_vec(fp_cost), .in_ready(fb_fwd_rdy_u),
                .out_valid(fb_fwd_v_w), .out_path_vec(fb_fwd_vec_w)
            );
        end else if (USE_V5_FB != 0) begin : gen_fb_fwd
            sgm_feedback_v5 #(
                .DMAX(DMAX), .P1(P1), .P2_BASE(P2_BASE), .P2_MIN(P2_MIN), .MODE_II2(FB_MODE_II2)
            ) u_fb_fwd (
                .clk(clk), .rst_n(rst_n),
                .in_valid(p0_v), .in_row_start(p0_x == 12'd0),
                .in_luma(p0_luma), .in_cost_vec(p0_cost), .in_ready(fb_fwd_rdy_u),
                .out_valid(fb_fwd_v_w), .out_path_vec(fb_fwd_vec_w)
            );
        end else begin : gen_fb_fwd_leg
            assign fb_fwd_rdy_u = 1'b1;
            assign fb_fwd_v_w   = 1'b0;
            assign fb_fwd_vec_w = {DMAX*PW{1'b0}};
        end
    endgenerate

    wire               s1_v_eff      = (FB_ANY != 0) ? fb_fwd_v_w : s1_v;
    wire [11:0]        s1_x_eff      = (USE_V6_FB != 0) ? ((FB_MODE_II2 != 0) ? p0d2_x      : p0d_x)      : ((USE_V5_FB != 0 && FB_MODE_II2 != 0) ? p0d_x      : s1_x);
    wire [11:0]        s1_y_eff      = (USE_V6_FB != 0) ? ((FB_MODE_II2 != 0) ? p0d2_y      : p0d_y)      : ((USE_V5_FB != 0 && FB_MODE_II2 != 0) ? p0d_y      : s1_y);
    wire [7:0]         s1_luma_eff   = (USE_V6_FB != 0) ? ((FB_MODE_II2 != 0) ? p0d2_luma   : p0d_luma)   : ((USE_V5_FB != 0 && FB_MODE_II2 != 0) ? p0d_luma   : s1_luma);
    wire [DMAX*6-1:0]  s1_cost_eff   = (USE_V6_FB != 0) ? ((FB_MODE_II2 != 0) ? p0d2_cost   : p0d_cost)   : ((USE_V5_FB != 0 && FB_MODE_II2 != 0) ? p0d_cost   : s1_cost);
    wire [DMAX*PW-1:0] s1_l_vec_eff  = (FB_ANY != 0) ? fb_fwd_vec_w : s1_l_vec;
    wire [DMAX*PW-1:0] s1_ul_vec_eff = (USE_V6_FB != 0) ? ((FB_MODE_II2 != 0) ? p0d2_ul_vec : p0d_ul_vec) : ((USE_V5_FB != 0 && FB_MODE_II2 != 0) ? p0d_ul_vec : s1_ul_vec);
    wire [DMAX*PW-1:0] s1_u_vec_eff  = (USE_V6_FB != 0) ? ((FB_MODE_II2 != 0) ? p0d2_u_vec  : p0d_u_vec)  : ((USE_V5_FB != 0 && FB_MODE_II2 != 0) ? p0d_u_vec  : s1_u_vec);
    wire [DMAX*PW-1:0] s1_ur_vec_eff = (USE_V6_FB != 0) ? ((FB_MODE_II2 != 0) ? p0d2_ur_vec : p0d_ur_vec) : ((USE_V5_FB != 0 && FB_MODE_II2 != 0) ? p0d_ur_vec : s1_ur_vec);

    integer cl_f;
    always @(posedge clk) begin
        if (!rst_n) begin
            cur_x <= 12'd0; cur_y <= 12'd0;
            p0_v <= 1'b0; p0_x <= 12'd0; p0_y <= 12'd0; p0_luma <= 8'd0; p0_cost <= {DMAX*6{1'b0}};
            ul_rd_r <= {DMAX*RW{1'b0}}; u_rd_r <= {DMAX*RW{1'b0}}; ur_rd_r <= {DMAX*RW{1'b0}};
            u_lum_r <= 8'd0; ur_lum_r <= 8'd0;
            prev_pix_luma <= 8'd0; ul_lum_hold <= 8'd0;
            l_prev_vec <= {DMAX*PW{1'b0}}; l_min_reg <= {PW{1'b0}}; ul_prev_hold <= {DMAX*RW{1'b0}};
            fp_v <= 1'b0; fp_rs <= 1'b0; fp_cost <= {DMAX*6{1'b0}}; fp_p2_rep <= {N_GRP8*7{1'b0}};
            s1_v <= 1'b0; s1_x <= 12'd0; s1_y <= 12'd0; s1_luma <= 8'd0;
            s1_cost <= {DMAX*6{1'b0}};
            s1_l_vec <= {DMAX*PW{1'b0}}; s1_ul_vec <= {DMAX*PW{1'b0}};
            s1_u_vec <= {DMAX*PW{1'b0}}; s1_ur_vec <= {DMAX*PW{1'b0}};
            p0d_v <= 1'b0; p0d_x <= 12'd0; p0d_y <= 12'd0; p0d_luma <= 8'd0; p0d_cost <= {DMAX*6{1'b0}};
            p0d_ul_vec <= {DMAX*PW{1'b0}}; p0d_u_vec <= {DMAX*PW{1'b0}}; p0d_ur_vec <= {DMAX*PW{1'b0}};
            p0d2_v <= 1'b0; p0d2_x <= 12'd0; p0d2_y <= 12'd0; p0d2_luma <= 8'd0; p0d2_cost <= {DMAX*6{1'b0}};
            p0d2_ul_vec <= {DMAX*PW{1'b0}}; p0d2_u_vec <= {DMAX*PW{1'b0}}; p0d2_ur_vec <= {DMAX*PW{1'b0}};
        end else begin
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

            // Align vertical paths with forward feedback latency (p0d / p0d2)
            p0d_v       <= s1_v;
            p0d_x       <= s1_x;
            p0d_y       <= s1_y;
            p0d_luma    <= s1_luma;
            p0d_cost    <= s1_cost;
            p0d_ul_vec  <= s1_ul_vec;
            p0d_u_vec   <= s1_u_vec;
            p0d_ur_vec  <= s1_ur_vec;

            p0d2_v      <= p0d_v;
            p0d2_x      <= p0d_x;
            p0d2_y      <= p0d_y;
            p0d2_luma   <= p0d_luma;
            p0d2_cost   <= p0d_cost;
            p0d2_ul_vec <= p0d_ul_vec;
            p0d2_u_vec  <= p0d_u_vec;
            p0d2_ur_vec <= p0d_ur_vec;

            fp_v <= p0_v;
            s1_v <= p0_v;
            if (p0_v) begin
                fp_rs   <= (p0_x == 12'd0);
                fp_cost <= p0_cost;
                for (cl_f = 0; cl_f < N_GRP8; cl_f = cl_f + 1)
                    fp_p2_rep[cl_f*7 +: 7] <= p2_l;
                ul_prev_hold  <= ul_rd_r;
                ul_lum_hold   <= u_lum_r;
                prev_pix_luma <= p0_luma;
                if (FB_ANY == 0) begin
                    l_prev_vec <= cur_l_w;
                    l_min_reg  <= min_vec_tree(cur_l_w);
                    s1_l_vec   <= cur_l_w;
                end
                s1_x      <= p0_x;
                s1_y      <= p0_y;
                s1_luma   <= p0_luma;
                s1_cost   <= p0_cost;
                s1_ul_vec <= cur_ul_w;
                s1_u_vec  <= cur_u_w;
                s1_ur_vec <= cur_ur_w;
            end
        end
    end

    // 2-stage pipelined rel6 normalizer -> dedicated FF->DRM36K write (0 logic levels into BRAM!)
    reg                 w0_v;
    reg [11:0]          w0_x;
    reg [7:0]           w0_luma;
    reg [DMAX*PW-1:0]   w0_ul_vec, w0_u_vec, w0_ur_vec;
    reg [N_GRP8*PW-1:0] w0_ul_gm,  w0_u_gm,  w0_ur_gm;

    reg                 w1_v;
    reg [11:0]          w1_x;
    reg [7:0]           w1_luma;
    reg [DMAX*RW-1:0]   w1_ul_rel6, w1_u_rel6, w1_ur_rel6;

    wire [N_GRP8*PW-1:0] s1_ul_gm_w = vec_grp8_min7(s1_ul_vec_eff);
    wire [N_GRP8*PW-1:0] s1_u_gm_w  = vec_grp8_min7(s1_u_vec_eff);
    wire [N_GRP8*PW-1:0] s1_ur_gm_w = vec_grp8_min7(s1_ur_vec_eff);

    wire [DMAX*RW-1:0]   w0_ul_rel6_w = path7_to_rel6_pregrp(w0_ul_vec, w0_ul_gm);
    wire [DMAX*RW-1:0]   w0_u_rel6_w  = path7_to_rel6_pregrp(w0_u_vec,  w0_u_gm);
    wire [DMAX*RW-1:0]   w0_ur_rel6_w = path7_to_rel6_pregrp(w0_ur_vec, w0_ur_gm);

    // =========================================================================
    // Stage 2: 写回 6-bit 跨行 BRAM + 单行交替反扫缓存 (USE_SWAP_BUF=1 砍半 fwd_buf DRM!)
    // =========================================================================
    localparam FWD_W = DMAX * 6 + DMAX * 9 + 8;

    // 窄行反转缓存 (替代原 648b/1288b 巨型 out_buf!, 34b 仍装入单 36b BRAM 字!):
    //   l_rec_buf: [33:26]=best_d, [25:10]=disp_q, [9:2]=luma, [1]=uniq_ok, [0]=has_valid
    //   r_disp_buf: [7:0]=right WTA disparity (8'hFF = invalid)
    (* syn_ramstyle = "block_ram" *) reg [33:0] l_rec_buf  [0:2*IMG_W-1];
    (* syn_ramstyle = "block_ram" *) reg [7:0]  r_disp_buf [0:3*IMG_W-1];

    reg wr_bank;
    wire [12:0] fwd_wr_addr = wr_bank ? ({1'b0, s1_x_eff} + IMG_W[12:0]) : {1'b0, s1_x_eff};

    reg [DMAX*9-1:0] s4_comb;
    integer d_s4;
    reg [8:0] sa_w, sb_w;
    always @(*) begin
        for (d_s4 = 0; d_s4 < DMAX; d_s4 = d_s4 + 1) begin
            sa_w = {2'b00, s1_l_vec_eff[d_s4*PW +: PW]} + {2'b00, s1_ul_vec_eff[d_s4*PW +: PW]};
            sb_w = {2'b00, s1_u_vec_eff[d_s4*PW +: PW]} + {2'b00, s1_ur_vec_eff[d_s4*PW +: PW]};
            s4_comb[d_s4*9 +: 9] = sa_w + sb_w;
        end
    end

    // =========================================================================
    // Stage 3: 180° 右->左反扫 + 融合左右 WTA + 独特性 + 参数化 Q4/Q6 等角亚像素
    // =========================================================================
    reg        bwd_act, bwd_src_bank, bwd_dst_bank;
    reg [11:0] bwd_x, bwd_y;
    reg        bwd_pend, bwd_pend_bank;
    reg [11:0] bwd_pend_y;

    reg               b1_v, b1_dst_bank;
    reg [11:0]        b1_x, b1_y;
    reg [FWD_W-1:0]   b1_entry;

    reg               b1b_v, b1b_dst_bank;
    reg [11:0]        b1b_x, b1b_y;
    reg [FWD_W-1:0]   b1b_entry;

    wire              sw_v, sw_sof_u, sw_eol, sw_busy_u;
    wire [11:0]       sw_rx, sw_ry;
    wire [FWD_W-1:0]  sw_entry;
    reg               sw_dst_bank;

    wire [FWD_W-1:0]  s1_pack_in = {s1_cost_eff, s4_comb, s1_luma_eff};
    wire              fwd_row_done = s1_v_eff && (s1_x_eff == IMG_W - 1);
    // Reserve feedback at BRAM issue (fixed return latency). b1_v is prior issue.
    wire bwd_issue = bwd_act && !((FB_ANY != 0) && (FB_MODE_II2 != 0) && b1_v);
    wire [12:0]       fwd_rd_addr = bwd_src_bank ? ({1'b0, bwd_x} + IMG_W[12:0]) : {1'b0, bwd_x};

    generate
        if (USE_SWAP_BUF != 0) begin : gen_swap_buf
            fwd_line_swap_v5 #(
                .IMG_W(IMG_W), .IMG_H(IMG_H), .ENTRY_W(FWD_W),
                .DRAIN_STRIDE((FB_ANY != 0 && FB_MODE_II2 != 0) ? 2 : 1)
            ) u_swap (
                .clk(clk), .rst_n(rst_n),
                .in_valid(s1_v_eff),
                .in_sof(s1_x_eff == 12'd0 && s1_y_eff == 12'd0),
                .in_data(s1_pack_in),
                .out_valid(sw_v), .out_sof(sw_sof_u), .out_eol(sw_eol),
                .out_rev_x(sw_rx), .out_rev_y(sw_ry), .out_data(sw_entry),
                .busy_drain(sw_busy_u)
            );
        end else begin : gen_pingpong_buf
            (* syn_ramstyle = "block_ram" *) reg [FWD_W-1:0] fwd_buf [0:2*IMG_W-1];
            always @(posedge clk) begin
                if (s1_v_eff)
                    fwd_buf[fwd_wr_addr] <= s1_pack_in;
                if (bwd_issue)
                    b1_entry <= fwd_buf[fwd_rd_addr];
            end
            assign sw_v = 1'b0; assign sw_sof_u = 1'b0; assign sw_eol = 1'b0;
            assign sw_rx = 12'd0; assign sw_ry = 12'd0; assign sw_entry = {FWD_W{1'b0}};
            assign sw_busy_u = 1'b0;
        end
    endgenerate

    wire              rev_v_in   = (USE_SWAP_BUF != 0) ? sw_v        : b1b_v;
    wire              rev_db_in  = (USE_SWAP_BUF != 0) ? sw_dst_bank : b1b_dst_bank;
    wire [11:0]       rev_x_in   = (USE_SWAP_BUF != 0) ? sw_rx       : b1b_x;
    wire [11:0]       rev_y_in   = (USE_SWAP_BUF != 0) ? sw_ry       : b1b_y;
    wire [FWD_W-1:0]  rev_ent_in = (USE_SWAP_BUF != 0) ? sw_entry    : b1b_entry;

    reg [7:0]         bwd_prev_luma;
    reg [DMAX*PW-1:0] r_prev_vec;
    reg [PW-1:0]      r_min_reg;

    wire [DMAX*6-1:0] f_cost6  = rev_ent_in[FWD_W-1 : DMAX*9 + 8];
    wire [DMAX*9-1:0] f_s4_vec = rev_ent_in[DMAX*9 + 7 : 8];
    wire [7:0]        f_luma   = rev_ent_in[7:0];

    // ---- v6 P1 seed3 timing cut: Pre-compute & 12-cluster replicate P2 at swap exit! ----
    reg               rp_v, rp_rs, rp_db;
    reg [11:0]        rp_x, rp_y;
    reg [7:0]         rp_luma, rp_prev_luma;
    reg [DMAX*6-1:0]  rp_cost;
    reg [DMAX*9-1:0]  rp_s4;
    reg [DMAX-1:0]    rp_mask;
    (* syn_preserve = 1 *) reg [N_GRP8*7-1:0] rp_p2_rep;

    wire [6:0] rp_p2_w = calc_p2_7b(f_luma, rp_prev_luma);

    // ---- v5/v6 P1.3: Optional clustered sgm_feedback_v5 or precomputed-P2 sgm_feedback_v6 ----
    wire               fb_bwd_v_w, fb_bwd_rdy_u;
    wire [DMAX*PW-1:0] fb_bwd_vec_w;
    generate
        if (USE_V6_FB != 0) begin : gen_fb_bwd_v6
            sgm_feedback_v6 #(
                .DMAX(DMAX), .P1(P1), .P2_BASE(P2_BASE), .P2_MIN(P2_MIN), .MODE_II2(FB_MODE_II2)
            ) u_fb_bwd (
                .clk(clk), .rst_n(rst_n),
                .in_valid(rp_v), .in_row_start(rp_rs),
                .in_p2_rep(rp_p2_rep), .in_cost_vec(rp_cost), .in_ready(fb_bwd_rdy_u),
                .out_valid(fb_bwd_v_w), .out_path_vec(fb_bwd_vec_w)
            );
        end else if (USE_V5_FB != 0) begin : gen_fb_bwd
            sgm_feedback_v5 #(
                .DMAX(DMAX), .P1(P1), .P2_BASE(P2_BASE), .P2_MIN(P2_MIN), .MODE_II2(FB_MODE_II2)
            ) u_fb_bwd (
                .clk(clk), .rst_n(rst_n),
                .in_valid(rev_v_in), .in_row_start(rev_x_in == IMG_W - 1),
                .in_luma(f_luma), .in_cost_vec(f_cost6), .in_ready(fb_bwd_rdy_u),
                .out_valid(fb_bwd_v_w), .out_path_vec(fb_bwd_vec_w)
            );
        end else begin : gen_fb_bwd_leg
            assign fb_bwd_rdy_u = 1'b1;
            assign fb_bwd_v_w   = 1'b0;
            assign fb_bwd_vec_w = {DMAX*PW{1'b0}};
        end
    endgenerate

    // Metadata align registers for USE_V5_FB reverse path (1 cycle for II=1, 2 cycles for II=2)
    reg               rb1_v, rb1_db, rb2_v, rb2_db;
    reg [11:0]        rb1_x, rb1_y, rb2_x, rb2_y;
    reg [7:0]         rb1_luma, rb2_luma;
    reg [DMAX*9-1:0]  rb1_s4, rb2_s4;
    reg [DMAX-1:0]    rb1_mask, rb2_mask;

    // A constant legacy mask must not rely on an empty @* sensitivity list.
    wire [DMAX-1:0] rev_lane_v;
    genvar d_lv;
    generate for (d_lv=0; d_lv<DMAX; d_lv=d_lv+1) begin : gen_lane_mask
        assign rev_lane_v[d_lv] = (STRICT_C63 == 0) || (f_cost6[d_lv*6 +: 6] != 6'd63);
    end endgenerate

    wire [6:0]         p2_r    = calc_p2_7b(f_luma, bwd_prev_luma);
    wire [DMAX*PW-1:0] cur_r_w = (rev_x_in == IMG_W - 1) ? cost6_to_path7(f_cost6) :
                                 sgm_step_premin(f_cost6, r_prev_vec, r_min_reg, p2_r);

    wire [DMAX*9-1:0]  s4_for_s5 = (FB_ANY != 0) ? ((FB_MODE_II2 != 0) ? rb2_s4 : rb1_s4) : f_s4_vec;
    wire [DMAX*PW-1:0] r_for_s5  = (FB_ANY != 0) ? fb_bwd_vec_w : cur_r_w;

    reg [DMAX*10-1:0] s5_comb;
    integer d_s5;
    always @(*) begin
        for (d_s5 = 0; d_s5 < DMAX; d_s5 = d_s5 + 1)
            s5_comb[d_s5*10 +: 10] = {1'b0, s4_for_s5[d_s5*9 +: 9]} + {3'b000, r_for_s5[d_s5*PW +: PW]};
    end

    // b2: 寄存 S5 -> 并行执行 2级流水左目 WTA (b2->b2m->b3) + 右目反扫对角 WTA Q[d]!
    reg               b2_v, b2_dst_bank;
    reg [11:0]        b2_x, b2_y;
    reg [7:0]         b2_luma;
    reg [DMAX*10-1:0] b2_s5;
    reg [DMAX-1:0]    b2_mask;

    wire [N_GRP8*18-1:0] b2_wta_grp8 = wta_grp8_10b_masked(b2_s5, b2_mask);

    // b2m: Registered 12x8-way WTA group winners -> final 12-way WTA in 2 levels!
    reg                 b2m_v, b2m_dst_bank;
    reg [11:0]          b2m_x, b2m_y;
    reg [7:0]           b2m_luma;
    reg [DMAX*10-1:0]   b2m_s5;
    reg [DMAX-1:0]      b2m_mask;
    reg [N_GRP8*18-1:0] b2m_grp8;

    wire [17:0] b2m_lwta_res = wta_final_from_grp8(b2m_grp8);
    wire [9:0]  b2m_min_c    = b2m_lwta_res[17:8];
    wire [7:0]  b2m_best_d   = b2m_lwta_res[7:0];

    // 右目反向对角 WTA 寄存器阵: Q[d] = {cost[9:0], d[7:0]}
    reg [17:0] rq_reg [0:DMAX-1];
    reg [17:0] rq_nxt [0:DMAX-1];
    integer dq_i;
    reg [17:0] rq_cand, rq_prev_sh;
    always @(*) begin
        for (dq_i = 0; dq_i < DMAX; dq_i = dq_i + 1) begin
            if (({4'd0, dq_i[7:0]} <= b2_x) && b2_mask[dq_i])
                rq_cand = {b2_s5[dq_i*10 +: 10], dq_i[7:0]};
            else
                rq_cand = {10'd1023, 8'd255};

            if ((b2_x == IMG_W - 1) || (dq_i == DMAX - 1))
                rq_prev_sh = {10'd1023, 8'd255};
            else
                rq_prev_sh = rq_reg[dq_i + 1];

            rq_nxt[dq_i] = (rq_cand <= rq_prev_sh) ? rq_cand : rq_prev_sh;
        end
    end
    // R is written five stages before L and read one stage later.
    // A third narrow R bank protects the tail of y from y+2 writes.
    function [1:0] next_rbank;
        input [1:0] b;
        begin next_rbank = (b == 2'd2) ? 2'd0 : b + 2'd1; end
    endfunction
    function [13:0] r_addr;
        input [1:0] b;
        input [11:0] x;
        begin
            case (b)
                1: r_addr = IMG_W + x;
                2: r_addr = 2*IMG_W + x;
                default: r_addr = {2'd0,x};
            endcase
        end
    endfunction
    reg [1:0] r_write_bank, r_consume_bank, r_response_bank;
    wire [13:0] r_wr_addr = r_addr(r_write_bank,b2_x);

    // b3 -> b3b -> b3c -> b3d -> l_rec_buf:
    //   3-stage pipelined non-adjacent uniqueness + Q4/Q6 restoring subpixel divider
    //   + dedicated 0-logic-level FF->BRAM write stage (eliminates -5.809ns setup violation!)
    reg               b3_v, b3_dst_bank;
    reg [11:0]        b3_x, b3_y;
    reg [7:0]         b3_luma;
    reg [DMAX*10-1:0] b3_s5;
    reg [DMAX-1:0]    b3_mask;
    reg [9:0]         b3_min_c;
    reg [7:0]         b3_best_d;

    // b3 combinational: 96:1 neighbor fetch (cm/c0/cp) + g/abs_num + 12-group non-adj min
    wire        b3_has_v_w  = (b3_best_d != 8'hFF) && ({1'b0, b3_best_d} < DMAX[8:0]);
    wire [7:0]  b3_d0_idx   = b3_has_v_w ? b3_best_d : 8'd0;
    wire [7:0]  b3_dm1_idx  = (b3_has_v_w && (b3_best_d > 8'd0))        ? (b3_best_d - 8'd1) : 8'd0;
    wire [7:0]  b3_dp1_idx  = (b3_has_v_w && (b3_best_d < DMAX - 1))    ? (b3_best_d + 8'd1) : 8'd0;
    wire [N_GRP8*10-1:0] b3_sec_grp8_w = sec_non_adj_grp8_10b_masked(b3_s5, b3_mask, b3_best_d);
    wire [9:0]  b3_cm_w   = (b3_has_v_w && (b3_best_d > 0))        ? b3_s5[b3_dm1_idx*10 +: 10] : 10'd0;
    wire [9:0]  b3_c0_w   = b3_has_v_w                             ? b3_s5[b3_d0_idx*10  +: 10] : 10'd0;
    wire [9:0]  b3_cp_w   = (b3_has_v_w && (b3_best_d < DMAX - 1)) ? b3_s5[b3_dp1_idx*10 +: 10] : 10'd0;
    wire [9:0]  b3_cmax_w = (b3_cm_w >= b3_cp_w) ? b3_cm_w : b3_cp_w;
    wire [9:0]  b3_g_w    = (b3_cmax_w >= b3_c0_w) ? (b3_cmax_w - b3_c0_w) : 10'd0;
    wire        b3_neg_w  = (b3_cm_w < b3_cp_w);
    wire [10:0] b3_abs_w  = b3_neg_w ? ({1'b0, b3_cp_w} - {1'b0, b3_cm_w})
                                     : ({1'b0, b3_cm_w} - {1'b0, b3_cp_w});
    wire [16:0] b3_rem0_w = ({6'd0, b3_abs_w} << (FRAC - 1)) + {8'd0, b3_g_w[9:1]};
    wire        b3_nb_ok  = (STRICT_C63 != 0) ? (b3_mask[b3_dm1_idx] && b3_mask[b3_dp1_idx]) : 1'b1;
    wire        b3_intr_w = b3_has_v_w && (b3_best_d > 8'd0) && (b3_best_d < DMAX[7:0] - 8'd1) && b3_nb_ok;
    wire [9:0] curve_g;
    wire [16:0] curve_rem;
    wire curve_neg,curve_intr;
    generate if (LOCAL_CURVE_V9 != 0) begin: precompute_curve
        sgm_local_curve_v9 #(.DMAX(DMAX),.FRAC(FRAC),.STRICT_C63(STRICT_C63)) u_curve(
            .clk(clk),.rst_n(rst_n),.in_valid(b2m_v),.costs(b2m_s5),.mask(b2m_mask),
            .winners(b2m_grp8),.b3_best(b3_best_d),.gain(curve_g),
            .remainder(curve_rem),.negative(curve_neg),.interior(curve_intr));
    end else begin: classic_curve
        assign curve_g=b3_g_w;
        assign curve_rem=b3_rem0_w;
        assign curve_neg=b3_neg_w;
        assign curve_intr=b3_intr_w;
    end endgenerate

    // b3b registers: hold initial divider state & 12-group non-adj mins
    reg                 b3b_v, b3b_dst_bank, b3b_neg, b3b_intr, b3b_has_v;
    reg [11:0]          b3b_x, b3b_y;
    reg [7:0]           b3b_luma, b3b_best_d;
    reg [9:0]           b3b_min_c, b3b_g;
    reg [16:0]          b3b_rem;
    reg [N_GRP8*10-1:0] b3b_sec_grp8;

    // b3b combinational: final 12->1 non-adj min (2 levels!) + first half of restoring divider
    wire [9:0] b3b_sec_c   = sec_final_from_grp8(b3b_sec_grp8);
    wire       b3b_uniq_ok = b3b_has_v && ((UNIQ_MARGIN == 0) ? 1'b1 :
                             ((b3b_sec_c == 10'd1023) || ((b3b_sec_c >= b3b_min_c) && ((b3b_sec_c - b3b_min_c) >= UNIQ_MARGIN[9:0]))));

    localparam integer DIV_SPLIT = (FRAC >= 6) ? 3 : 2;
    function [23:0] div_half_hi;
        input [16:0] rem_in;
        input [9:0]  g_in;
        reg [16:0] r, sh;
        reg [6:0]  m;
        integer k;
        begin
            r = rem_in;
            m = 7'd0;
            if (g_in != 10'd0) begin
                for (k = FRAC - 1; k >= DIV_SPLIT; k = k - 1) begin
                    sh = {7'd0, g_in} << k;
                    if (r >= sh) begin
                        r = r - sh;
                        m = m | (7'd1 << k);
                    end
                end
            end
            div_half_hi = {m, r};
        end
    endfunction

    wire [23:0] b3b_div_hi_w = div_half_hi(b3b_rem, b3b_g);

    // b3c registers: hold mid-divider state & uniq_ok & has_valid
    reg        b3c_v, b3c_dst_bank, b3c_neg, b3c_intr, b3c_uniq_ok, b3c_has_v;
    reg [11:0] b3c_x, b3c_y;
    reg [7:0]  b3c_luma, b3c_best_d;
    reg [9:0]  b3c_g;
    reg [16:0] b3c_rem;
    reg [6:0]  b3c_mag;

    // b3c combinational: second half of restoring divider + signed offset & clamp
    function [15:0] div_half_lo_and_clamp;
        input [16:0] rem_in;
        input [6:0]  mag_in;
        input [9:0]  g_in;
        input [7:0]  bd_in;
        input        neg_in;
        input        intr_in;
        reg [16:0]        r, sh;
        reg [6:0]         m;
        reg signed [15:0] dc;
        integer k;
        begin
            r = rem_in;
            m = mag_in;
            if (intr_in) begin
                if (g_in != 10'd0) begin
                    for (k = DIV_SPLIT - 1; k >= 0; k = k - 1) begin
                        sh = {7'd0, g_in} << k;
                        if (r >= sh) begin
                            r = r - sh;
                            m = m | (7'd1 << k);
                        end
                    end
                end
                if (!neg_in)
                    dc = $signed({8'd0, bd_in} << FRAC) + $signed({9'd0, m});
                else
                    dc = $signed({8'd0, bd_in} << FRAC) - $signed({9'd0, m});
                if (dc < 0)
                    dc = 16'sd0;
                else if (dc > ((DMAX << FRAC) - 1))
                    dc = ((DMAX << FRAC) - 1);
            end else begin
                dc = $signed({8'd0, bd_in} << FRAC);
            end
            div_half_lo_and_clamp = dc[15:0];
        end
    endfunction

    wire [15:0] b3c_disp_q_w = b3c_has_v ? div_half_lo_and_clamp(b3c_rem, b3c_mag, b3c_g, b3c_best_d, b3c_neg, b3c_intr) : INVALID_Q4;

    // b3d registers: 0-logic-level FF->DRM36K write stage for l_rec_buf!
    reg        b3d_v, b3d_dst_bank;
    reg [11:0] b3d_x, b3d_y;
    reg [12:0] b3d_wr_addr;
    reg [33:0] b3d_word;

    wire b3_row_done = b3d_v && (b3d_x == 12'd0);
    wire b3_rd_bank  = b3d_dst_bank;
    wire [11:0] b3_rd_y = b3d_y;

    // =========================================================================
    // Stage 4: 正向同步读取 l_rec_buf + r_disp_buf -> LRC 校验
    // =========================================================================
    reg        lrc_rd_act, lrc_rd_bank;
    reg [11:0] lrc_rd_x, lrc_rd_y;
    reg        lrc_pend, lrc_pend_bank;
    reg [11:0] lrc_pend_y;

    wire [12:0] l_rd_addr = lrc_rd_bank ? ({1'b0, lrc_rd_x} + IMG_W[12:0]) : {1'b0, lrc_rd_x};
    reg        l1_v, l1_bank;
    reg [11:0] l1_x, l1_y;
    reg [33:0] l1_rec;

    wire [7:0]  dl_l1   = l1_rec[33:26];
    wire [11:0] xr_l1   = (l1_x >= {4'd0, dl_l1}) ? (l1_x - {4'd0, dl_l1}) : 12'd0;
    wire [13:0] r_rd_a1 = r_addr(r_response_bank,xr_l1);

    reg        l2_v;
    reg [11:0] l2_x, l2_y;
    reg [33:0] l2_rec;
    reg [7:0]  l2_dr;

    wire [7:0]  dl_l2    = l2_rec[33:26];
    wire [15:0] dq4_l2   = l2_rec[25:10];
    wire [7:0]  lum_l2   = l2_rec[9:2];
    wire        uniq_l2  = l2_rec[1];
    wire        hasv_l2  = l2_rec[0];
    wire [7:0]  lrc_diff = (dl_l2 >= l2_dr) ? (dl_l2 - l2_dr) : (l2_dr - dl_l2);
    wire        lrc_match = hasv_l2 && (dl_l2 != 8'hFF) && (l2_dr != 8'hFF) && (l2_x >= {4'd0, dl_l2}) && (dl_l2 > 8'd0) && (lrc_diff <= LRC_THRESH[7:0]);
    wire        lrc_ok   = lrc_match && uniq_l2;

    reg        raw_v_r;
    reg [11:0] raw_x_r, raw_y_r;
    reg [15:0] raw_q4_r;
    reg [7:0]  raw_luma_r;
    reg [1:0]  raw_flags_r; // [1]=uniq_ok, [0]=lrc_match

    integer q_rst, cl_r;
    always @(posedge clk) begin
        if (!rst_n) begin
            wr_bank <= 1'b0;
            bwd_act <= 1'b0; bwd_src_bank <= 1'b0; bwd_dst_bank <= 1'b0;
            bwd_x <= 12'd0; bwd_y <= 12'd0;
            bwd_pend <= 1'b0; bwd_pend_bank <= 1'b0; bwd_pend_y <= 12'd0;
            b1_v <= 1'b0; b1_dst_bank <= 1'b0; b1_x <= 12'd0; b1_y <= 12'd0;
            b1b_v <= 1'b0; b1b_dst_bank <= 1'b0; b1b_x <= 12'd0; b1b_y <= 12'd0; b1b_entry <= {FWD_W{1'b0}};
            sw_dst_bank <= 1'b0;
            r_write_bank <= 0;
            r_consume_bank <= 0;
            r_response_bank <= 0;
            rp_v <= 1'b0; rp_rs <= 1'b0; rp_db <= 1'b0; rp_x <= 12'd0; rp_y <= 12'd0;
            rp_luma <= 8'd0; rp_prev_luma <= 8'd0; rp_cost <= {DMAX*6{1'b0}};
            rp_s4 <= {DMAX*9{1'b0}}; rp_mask <= {DMAX{1'b1}}; rp_p2_rep <= {N_GRP8*7{1'b0}};
            rb1_v <= 1'b0; rb1_db <= 1'b0; rb1_x <= 12'd0; rb1_y <= 12'd0; rb1_luma <= 8'd0; rb1_s4 <= {DMAX*9{1'b0}}; rb1_mask <= {DMAX{1'b1}};
            rb2_v <= 1'b0; rb2_db <= 1'b0; rb2_x <= 12'd0; rb2_y <= 12'd0; rb2_luma <= 8'd0; rb2_s4 <= {DMAX*9{1'b0}}; rb2_mask <= {DMAX{1'b1}};
            bwd_prev_luma <= 8'd0; r_prev_vec <= {DMAX*PW{1'b0}}; r_min_reg <= {PW{1'b0}};
            b2_v <= 1'b0; b2_dst_bank <= 1'b0; b2_x <= 12'd0; b2_y <= 12'd0;
            b2_luma <= 8'd0; b2_s5 <= {DMAX*10{1'b0}}; b2_mask <= {DMAX{1'b1}};
            b2m_v <= 1'b0; b2m_dst_bank <= 1'b0; b2m_x <= 12'd0; b2m_y <= 12'd0;
            b2m_luma <= 8'd0; b2m_s5 <= {DMAX*10{1'b0}}; b2m_mask <= {DMAX{1'b1}}; b2m_grp8 <= {N_GRP8*18{1'b1}};
            for (q_rst = 0; q_rst < DMAX; q_rst = q_rst + 1)
                rq_reg[q_rst] <= {10'd1023, 8'd255};
            b3_v <= 1'b0; b3_dst_bank <= 1'b0; b3_x <= 12'd0; b3_y <= 12'd0;
            b3_luma <= 8'd0; b3_s5 <= {DMAX*10{1'b0}}; b3_mask <= {DMAX{1'b1}}; b3_min_c <= 10'd1023; b3_best_d <= 8'd0;
            b3b_v <= 1'b0; b3b_dst_bank <= 1'b0; b3b_neg <= 1'b0; b3b_intr <= 1'b0; b3b_has_v <= 1'b0;
            b3b_x <= 12'd0; b3b_y <= 12'd0; b3b_luma <= 8'd0; b3b_best_d <= 8'd0;
            b3b_min_c <= 10'd1023; b3b_g <= 10'd0; b3b_rem <= 17'd0; b3b_sec_grp8 <= {N_GRP8*10{1'b1}};
            b3c_v <= 1'b0; b3c_dst_bank <= 1'b0; b3c_neg <= 1'b0; b3c_intr <= 1'b0; b3c_uniq_ok <= 1'b0; b3c_has_v <= 1'b0;
            b3c_x <= 12'd0; b3c_y <= 12'd0; b3c_luma <= 8'd0; b3c_best_d <= 8'd0;
            b3c_g <= 10'd0; b3c_rem <= 17'd0; b3c_mag <= 7'd0;
            b3d_v <= 1'b0; b3d_dst_bank <= 1'b0; b3d_x <= 12'd0; b3d_y <= 12'd0;
            b3d_wr_addr <= 13'd0; b3d_word <= 34'd0;
            w0_v <= 1'b0; w0_x <= 12'd0; w0_luma <= 8'd0;
            w0_ul_vec <= {DMAX*PW{1'b0}}; w0_u_vec <= {DMAX*PW{1'b0}}; w0_ur_vec <= {DMAX*PW{1'b0}};
            w0_ul_gm <= {N_GRP8*PW{1'b0}}; w0_u_gm <= {N_GRP8*PW{1'b0}}; w0_ur_gm <= {N_GRP8*PW{1'b0}};
            w1_v <= 1'b0; w1_x <= 12'd0; w1_luma <= 8'd0;
            w1_ul_rel6 <= {DMAX*RW{1'b0}}; w1_u_rel6 <= {DMAX*RW{1'b0}}; w1_ur_rel6 <= {DMAX*RW{1'b0}};
            lrc_rd_act <= 1'b0; lrc_rd_bank <= 1'b0; lrc_rd_x <= 12'd0; lrc_rd_y <= 12'd0;
            lrc_pend <= 1'b0; lrc_pend_bank <= 1'b0; lrc_pend_y <= 12'd0;
            l1_v <= 1'b0; l1_bank <= 1'b0; l1_x <= 12'd0; l1_y <= 12'd0; l1_rec <= 34'd0;
            l2_v <= 1'b0; l2_x <= 12'd0; l2_y <= 12'd0; l2_rec <= 34'd0; l2_dr <= 8'd0;
            raw_v_r <= 1'b0; raw_x_r <= 12'd0; raw_y_r <= 12'd0;
            raw_q4_r <= INVALID_Q4; raw_luma_r <= 8'd0; raw_flags_r <= 2'd0;
        end else begin
            // Stage 2: 2-stage pipelined 6-bit rel6 normalizer -> 0-logic-level DRM36K write!
            w0_v <= s1_v_eff;
            if (s1_v_eff) begin
                w0_x      <= s1_x_eff;
                w0_luma   <= s1_luma_eff;
                w0_ul_vec <= s1_ul_vec_eff;
                w0_u_vec  <= s1_u_vec_eff;
                w0_ur_vec <= s1_ur_vec_eff;
                w0_ul_gm  <= s1_ul_gm_w;
                w0_u_gm   <= s1_u_gm_w;
                w0_ur_gm  <= s1_ur_gm_w;
                if (s1_x_eff == IMG_W - 1)
                    wr_bank <= ~wr_bank;
            end
            w1_v <= w0_v;
            if (w0_v) begin
                w1_x       <= w0_x;
                w1_luma    <= w0_luma;
                w1_ul_rel6 <= w0_ul_rel6_w;
                w1_u_rel6  <= w0_u_rel6_w;
                w1_ur_rel6 <= w0_ur_rel6_w;
            end
            if (w1_v) begin
                prev_luma_u[w1_x]  <= w1_luma;
                prev_luma_ur[w1_x] <= w1_luma;
                ul_row[w1_x]       <= w1_ul_rel6;
                u_row[w1_x]        <= w1_u_rel6;
                ur_row[w1_x]       <= w1_ur_rel6;
            end
            if (sw_v && sw_eol)
                sw_dst_bank <= ~sw_dst_bank;

            // Stage 3A: Legacy ping-pong read control (inactive when USE_SWAP_BUF=1)
            b1_v <= bwd_issue;
            if (bwd_issue) begin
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
                            bwd_pend_y    <= s1_y_eff;
                        end
                    end else if (fwd_row_done) begin
                        bwd_src_bank <= wr_bank;
                        bwd_y        <= s1_y_eff;
                        bwd_x        <= IMG_W[11:0] - 12'd1;
                    end else begin
                        bwd_act <= 1'b0;
                    end
                end else begin
                    bwd_x <= bwd_x - 12'd1;
                    if (fwd_row_done) begin
                        bwd_pend      <= 1'b1;
                        bwd_pend_bank <= wr_bank;
                        bwd_pend_y    <= s1_y_eff;
                    end
                end
            end else if (bwd_act) begin
                if (fwd_row_done) begin
                    bwd_pend <= 1'b1;
                    bwd_pend_bank <= wr_bank;
                    bwd_pend_y <= s1_y_eff;
                end
            end else if (USE_SWAP_BUF == 0) begin
                if (bwd_pend) begin
                    bwd_act      <= 1'b1;
                    bwd_src_bank <= bwd_pend_bank;
                    bwd_y        <= bwd_pend_y;
                    bwd_x        <= IMG_W[11:0] - 12'd1;
                    bwd_pend     <= fwd_row_done;
                    if (fwd_row_done) begin
                        bwd_pend_bank <= wr_bank;
                        bwd_pend_y    <= s1_y_eff;
                    end
                end else if (fwd_row_done) begin
                    bwd_act      <= 1'b1;
                    bwd_src_bank <= wr_bank;
                    bwd_y        <= s1_y_eff;
                    bwd_x        <= IMG_W[11:0] - 12'd1;
                end
            end

            // Stage 3A-b (B0b)
            b1b_v <= b1_v;
            if (b1_v) begin
                b1b_entry    <= b1_entry;
                b1b_x        <= b1_x;
                b1b_y        <= b1_y;
                b1b_dst_bank <= b1_dst_bank;
            end

            // Reverse pre-compute stage (USE_V6_FB=1): registers P2_rep + aligns s4/mask/cost at swap exit!
            rp_v <= rev_v_in;
            if (rev_v_in) begin
                rp_rs        <= (rev_x_in == IMG_W - 1);
                rp_db        <= rev_db_in;
                rp_x         <= rev_x_in;
                rp_y         <= rev_y_in;
                rp_luma      <= f_luma;
                rp_prev_luma <= f_luma;
                rp_cost      <= f_cost6;
                rp_s4        <= f_s4_vec;
                rp_mask      <= rev_lane_v;
                for (cl_r = 0; cl_r < N_GRP8; cl_r = cl_r + 1)
                    rp_p2_rep[cl_r*7 +: 7] <= rp_p2_w;
            end

            // Metadata alignment for USE_V5_FB / USE_V6_FB reverse path
            if (USE_V6_FB != 0) begin
                rb1_v <= rp_v;
                if (rp_v) begin
                    rb1_db   <= rp_db;
                    rb1_x    <= rp_x;
                    rb1_y    <= rp_y;
                    rb1_luma <= rp_luma;
                    rb1_s4   <= rp_s4;
                    rb1_mask <= rp_mask;
                end
            end else begin
                rb1_v <= rev_v_in;
                if (rev_v_in) begin
                    rb1_db   <= rev_db_in;
                    rb1_x    <= rev_x_in;
                    rb1_y    <= rev_y_in;
                    rb1_luma <= f_luma;
                    rb1_s4   <= f_s4_vec;
                    rb1_mask <= rev_lane_v;
                end
            end
            rb2_v    <= rb1_v;
            rb2_db   <= rb1_db;
            rb2_x    <= rb1_x;
            rb2_y    <= rb1_y;
            rb2_luma <= rb1_luma;
            rb2_s4   <= rb1_s4;
            rb2_mask <= rb1_mask;

            // Stage 3B: 180° 递推 -> b2
            if (FB_ANY != 0) begin
                b2_v <= fb_bwd_v_w;
                if (fb_bwd_v_w) begin
                    b2_dst_bank <= (FB_MODE_II2 != 0) ? rb2_db   : rb1_db;
                    b2_x        <= (FB_MODE_II2 != 0) ? rb2_x    : rb1_x;
                    b2_y        <= (FB_MODE_II2 != 0) ? rb2_y    : rb1_y;
                    b2_luma     <= (FB_MODE_II2 != 0) ? rb2_luma : rb1_luma;
                    b2_mask     <= (FB_MODE_II2 != 0) ? rb2_mask : rb1_mask;
                    b2_s5       <= s5_comb;
                end
            end else begin
                b2_v <= rev_v_in;
                if (rev_v_in) begin
                    r_prev_vec    <= cur_r_w;
                    r_min_reg     <= min_vec_tree(cur_r_w);
                    bwd_prev_luma <= f_luma;
                    b2_dst_bank   <= rev_db_in;
                    b2_x          <= rev_x_in;
                    b2_y          <= rev_y_in;
                    b2_luma       <= f_luma;
                    b2_mask       <= rev_lane_v;
                    b2_s5         <= s5_comb;
                end
            end

            // Stage 3C-1: b2 -> b2m (12x8-way Left WTA) + Right Diagonal WTA -> r_disp_buf!
            b2m_v <= b2_v;
            if (b2_v) begin
                for (q_rst = 0; q_rst < DMAX; q_rst = q_rst + 1)
                    rq_reg[q_rst] <= rq_nxt[q_rst];
                if (b2_x == 0) r_write_bank <= next_rbank(r_write_bank);
                r_disp_buf[r_wr_addr] <= rq_nxt[0][7:0];

                b2m_dst_bank <= b2_dst_bank;
                b2m_x        <= b2_x;
                b2m_y        <= b2_y;
                b2m_luma     <= b2_luma;
                b2m_s5       <= b2_s5;
                b2m_mask     <= b2_mask;
                b2m_grp8     <= b2_wta_grp8;
            end

            // Stage 3C-2: b2m -> b3 (final 12-way Left WTA)
            b3_v <= b2m_v;
            if (b2m_v) begin
                b3_dst_bank <= b2m_dst_bank;
                b3_x        <= b2m_x;
                b3_y        <= b2m_y;
                b3_luma     <= b2m_luma;
                b3_s5       <= b2m_s5;
                b3_mask     <= b2m_mask;
                b3_min_c    <= b2m_min_c;
                b3_best_d   <= b2m_best_d;
            end

            // Stage 3D-1: b3 -> b3b (neighbor mux + g/rem0 + 12-group non-adj min)
            b3b_v <= b3_v;
            if (b3_v) begin
                b3b_dst_bank <= b3_dst_bank;
                b3b_x        <= b3_x;
                b3b_y        <= b3_y;
                b3b_luma     <= b3_luma;
                b3b_best_d   <= b3_best_d;
                b3b_min_c    <= b3_min_c;
                b3b_g        <= curve_g;
                b3b_rem      <= curve_rem;
                b3b_neg      <= curve_neg;
                b3b_intr     <= curve_intr;
                b3b_has_v    <= b3_has_v_w;
                b3b_sec_grp8 <= b3_sec_grp8_w;
            end

            // Stage 3D-2: b3b -> b3c (divider hi half + final non-adj uniq)
            b3c_v <= b3b_v;
            if (b3b_v) begin
                b3c_dst_bank <= b3b_dst_bank;
                b3c_x        <= b3b_x;
                b3c_y        <= b3b_y;
                b3c_luma     <= b3b_luma;
                b3c_best_d   <= b3b_best_d;
                b3c_g        <= b3b_g;
                b3c_neg      <= b3b_neg;
                b3c_intr     <= b3b_intr;
                b3c_has_v    <= b3b_has_v;
                b3c_uniq_ok  <= b3b_uniq_ok;
                b3c_mag      <= b3b_div_hi_w[23:17];
                b3c_rem      <= b3b_div_hi_w[16:0];
            end

            // Stage 3D-3: b3c -> b3d (divider lo half + clamp -> dedicated BRAM write FF!)
            b3d_v <= b3c_v;
            if (b3c_v) begin
                b3d_dst_bank <= b3c_dst_bank;
                b3d_x        <= b3c_x;
                b3d_y        <= b3c_y;
                b3d_wr_addr  <= b3c_dst_bank ? ({1'b0, b3c_x} + IMG_W[12:0]) : {1'b0, b3c_x};
                b3d_word     <= {b3c_best_d, b3c_disp_q_w, b3c_luma, b3c_uniq_ok, b3c_has_v};
            end

            // Stage 3D-4: 0-logic-level FF -> l_rec_buf BRAM write!
            if (b3d_v) begin
                l_rec_buf[b3d_wr_addr] <= b3d_word;
            end

            // Stage 4A: 正向读 l_rec_buf -> l1
            l1_v <= lrc_rd_act;
            if (lrc_rd_act) begin
                r_response_bank <= r_consume_bank;
                if (lrc_rd_x == IMG_W-1) r_consume_bank <= next_rbank(r_consume_bank);
                l1_bank <= lrc_rd_bank;
                l1_x    <= lrc_rd_x;
                l1_y    <= lrc_rd_y;
                l1_rec  <= l_rec_buf[l_rd_addr];
                if (lrc_rd_x == IMG_W - 1) begin
                    if (lrc_pend) begin
                        lrc_rd_bank <= lrc_pend_bank;
                        lrc_rd_y    <= lrc_pend_y;
                        lrc_rd_x    <= 12'd0;
                        lrc_pend    <= b3_row_done;
                        if (b3_row_done) begin
                            lrc_pend_bank <= b3_rd_bank;
                            lrc_pend_y    <= b3_rd_y;
                        end
                    end else if (b3_row_done) begin
                        lrc_rd_bank <= b3_rd_bank;
                        lrc_rd_y    <= b3_rd_y;
                        lrc_rd_x    <= 12'd0;
                    end else begin
                        lrc_rd_act <= 1'b0;
                    end
                end else begin
                    lrc_rd_x <= lrc_rd_x + 12'd1;
                    if (b3_row_done) begin
                        lrc_pend      <= 1'b1;
                        lrc_pend_bank <= b3_rd_bank;
                        lrc_pend_y    <= b3_rd_y;
                    end
                end
            end else begin
                if (lrc_pend) begin
                    lrc_rd_act  <= 1'b1;
                    lrc_rd_bank <= lrc_pend_bank;
                    lrc_rd_y    <= lrc_pend_y;
                    lrc_rd_x    <= 12'd0;
                    lrc_pend    <= b3_row_done;
                    if (b3_row_done) begin
                        lrc_pend_bank <= b3_rd_bank;
                        lrc_pend_y    <= b3_rd_y;
                    end
                end else if (b3_row_done) begin
                    lrc_rd_act  <= 1'b1;
                    lrc_rd_bank <= b3_rd_bank;
                    lrc_rd_y    <= b3_rd_y;
                    lrc_rd_x    <= 12'd0;
                end
            end

            // Stage 4B: l1 同步读 r_disp_buf -> l2
            l2_v <= l1_v;
            if (l1_v) begin
                l2_x   <= l1_x;
                l2_y   <= l1_y;
                l2_rec <= l1_rec;
                l2_dr  <= r_disp_buf[r_rd_a1];
            end

            // Stage 4C: l2 -> raw_v_r
            raw_v_r     <= l2_v;
            raw_x_r     <= l2_x;
            raw_y_r     <= l2_y;
            raw_q4_r    <= lrc_ok ? dq4_l2 : INVALID_Q4;
            raw_luma_r  <= lum_l2;
            raw_flags_r <= {uniq_l2, lrc_match};
        end
    end

    // =========================================================================
    // Stage 5: 5x5 抗噪 1-2-1 修剪中值滤波 (同步 1R1W 84-bit 打包 BRAM)
    // =========================================================================
    localparam MED_LAG = 2 * IMG_W + 2;
    reg [15:0] med_drain;
    wire med_step = raw_v_r || (med_drain != 16'd0);
    reg [31:0] med_cnt;
    reg [11:0] med_wr_x, med_ox, med_oy;

    // Each row commit is >= IMG_W cycles apart. LRC has an independent
    // read port and drains at one pixel per clock, even during input stalls.
    assign out_swap_busy = sw_busy_u || (med_drain != 16'd0);
`ifdef V7_CHECK
    always @(posedge clk) if (rst_n) begin
        if (b2_v && l1_v && r_wr_addr == r_rd_a1) $fatal(1,"LRC right collision");
        if (b3d_v && lrc_rd_act && b3d_wr_addr == l_rd_addr) $fatal(1,"LRC left collision");
        if (b3_row_done && lrc_rd_act && lrc_rd_x != IMG_W-1) $fatal(1,"LRC credit exhausted");
        if (USE_V6_FB && rp_v && !fb_bwd_rdy_u) $fatal(1,"missed reverse feedback slot");
        if (USE_V6_FB && fp_v && !fb_fwd_rdy_u) $fatal(1,"missed forward feedback slot");
    end
`endif

    wire        med_sof_rst  = raw_v_r && (raw_x_r == 12'd0) && (raw_y_r == 12'd0);
    wire [31:0] mstep_cur    = med_sof_rst ? 32'd0 : med_cnt;
    wire [11:0] mwr_x_eff    = med_sof_rst ? 12'd0 : med_wr_x;
    wire        med_emit_pre = med_step && (mstep_cur >= MED_LAG);
    wire [11:0] med_cx_pre   = med_sof_rst ? 12'd0 : med_ox;
    wire [11:0] med_cy_pre   = med_sof_rst ? 12'd0 : med_oy;

    (* syn_ramstyle = "block_ram" *) reg [83:0] mlb_pack [0:IMG_W-1];

    reg        m1_step, m1_emit;
    reg [11:0] m1_x, m1_cx, m1_cy;
    reg [15:0] m1_din;
    reg [7:0]  m1_lum;
    reg [1:0]  m1_flg;
    reg [83:0] m1_pack;

    wire [15:0] med_in_mux = raw_v_r ? raw_q4_r    : INVALID_Q4;
    wire [7:0]  lum_in_mux = raw_v_r ? raw_luma_r  : 8'd0;
    wire [1:0]  flg_in_mux = raw_v_r ? raw_flags_r : 2'd0;

    always @(posedge clk) begin
        if (!rst_n) begin
            med_drain <= 16'd0; med_cnt <= 32'd0; med_wr_x <= 12'd0;
            med_ox <= 12'd0; med_oy <= 12'd0;
            m1_step <= 1'b0; m1_emit <= 1'b0; m1_x <= 12'd0; m1_cx <= 12'd0; m1_cy <= 12'd0;
            m1_din <= INVALID_Q4; m1_lum <= 8'd0; m1_flg <= 2'd0; m1_pack <= 84'd0;
        end else begin
            m1_step <= med_step;
            m1_emit <= med_emit_pre && (med_cy_pre < IMG_H);
            m1_x    <= mwr_x_eff;
            m1_cx   <= med_cx_pre;
            m1_cy   <= med_cy_pre;
            m1_din  <= med_in_mux;
            m1_lum  <= lum_in_mux;
            m1_flg  <= flg_in_mux;
            if (med_step)
                m1_pack <= mlb_pack[mwr_x_eff];

            if (med_sof_rst) begin
                med_cnt   <= 32'd1;
                med_wr_x  <= (IMG_W > 1) ? 12'd1 : 12'd0;
                med_drain <= 16'd0;
                med_ox    <= 12'd0;
                med_oy    <= 12'd0;
            end else if (med_step) begin
                med_cnt  <= med_cnt + 32'd1;
                med_wr_x <= (med_wr_x == IMG_W - 1) ? 12'd0 : (med_wr_x + 12'd1);
                if (med_cnt >= MED_LAG) begin
                    if (med_ox == IMG_W - 1) begin
                        med_ox <= 12'd0;
                        med_oy <= med_oy + 12'd1;
                    end else begin
                        med_ox <= med_ox + 12'd1;
                    end
                end
                if (raw_v_r && (raw_x_r == IMG_W - 1) && (raw_y_r == IMG_H - 1))
                    med_drain <= MED_LAG[15:0];
                else if (!raw_v_r && med_drain != 16'd0)
                    med_drain <= med_drain - 16'd1;
            end
        end
    end

    reg [15:0] mwin [0:4][0:4];
    reg [7:0]  lwin [0:4];
    reg [1:0]  fwin [0:4];
    integer mr, mc;

    wire [15:0] m1_lb0 = m1_pack[83:68];
    wire [15:0] m1_lb1 = m1_pack[67:52];
    wire [15:0] m1_lb2 = m1_pack[51:36];
    wire [15:0] m1_lb3 = m1_pack[35:20];
    wire [7:0]  m1_ll2 = m1_pack[19:12];
    wire [7:0]  m1_ll3 = m1_pack[11:4];
    wire [1:0]  m1_fl2 = m1_pack[3:2];
    wire [1:0]  m1_fl3 = m1_pack[1:0];

    always @(posedge clk) begin
        if (!rst_n) begin
            for (mr = 0; mr < 5; mr = mr + 1) begin
                lwin[mr] <= 8'd0;
                fwin[mr] <= 2'd0;
                for (mc = 0; mc < 5; mc = mc + 1)
                    mwin[mr][mc] <= INVALID_Q4;
            end
        end else if (m1_step) begin
            for (mr = 0; mr < 5; mr = mr + 1) begin
                for (mc = 0; mc < 4; mc = mc + 1)
                    mwin[mr][mc] <= mwin[mr][mc + 1];
            end
            for (mc = 0; mc < 4; mc = mc + 1) begin
                lwin[mc] <= lwin[mc + 1];
                fwin[mc] <= fwin[mc + 1];
            end

            mwin[0][4] <= m1_lb0;
            mwin[1][4] <= m1_lb1;
            mwin[2][4] <= m1_lb2;
            mwin[3][4] <= m1_lb3;
            mwin[4][4] <= m1_din;
            lwin[4]    <= m1_ll2;
            fwin[4]    <= m1_fl2;

            mlb_pack[m1_x] <= {m1_lb1, m1_lb2, m1_lb3, m1_din, m1_ll3, m1_lum, m1_fl3, m1_flg};
        end
    end

    // 5 级流水 25 节点奇偶排序网络
    reg [399:0] s0_vec;
    integer wr, wc, idx_w;
    reg signed [12:0] ry_w, rx_w;
    reg [15:0]  val_w;

    always @(*) begin
        for (wr = 0; wr < 5; wr = wr + 1) begin
            for (wc = 0; wc < 5; wc = wc + 1) begin
                idx_w = wr * 5 + wc;
                ry_w  = $signed({1'b0, m1_cy}) + wr - 13'sd2;
                rx_w  = $signed({1'b0, m1_cx}) + wc - 13'sd2;
                if (ry_w < 0 || ry_w >= IMG_H || rx_w < 0 || rx_w >= IMG_W)
                    val_w = INVALID_Q4;
                else if (wc < 4)
                    val_w = mwin[wr][wc + 1];
                else begin
                    case (wr)
                        0: val_w = m1_lb0;
                        1: val_w = m1_lb1;
                        2: val_w = m1_lb2;
                        3: val_w = m1_lb3;
                        default: val_w = m1_din;
                    endcase
                end
                s0_vec[idx_w*16 +: 16] = val_w;
            end
        end
    end

localparam MW=((DMAX<=32)?5:((DMAX<=64)?6:7))+FRAC;
reg [15:0] valpipe; reg [49:0] tag [0:15]; reg [24:0] mask; reg [2:0] nrow [0:4];
reg [3:0] na, nb; reg [2:0] nc; reg [4:0] count [3:15];
reg p5_v; reg [11:0] p5_x,p5_y; reg [15:0] p5_raw; reg [7:0] p5_lum; reg [1:0] p5_flg; reg [4:0] p5_vc;
reg [MW-1:0] ma, mb, med_c; integer ii;
reg [MW-1:0] a0_0;
reg [MW-1:0] a0_1;
reg [MW-1:0] a0_2;
reg [MW-1:0] a0_3;
reg [MW-1:0] a0_4;
reg [MW-1:0] a0_5;
reg [MW-1:0] a0_6;
reg [MW-1:0] a0_7;
reg [MW-1:0] a0_8;
reg [MW-1:0] a0_9;
reg [MW-1:0] a0_10;
reg [MW-1:0] a0_11;
reg [MW-1:0] a0_12;
reg [MW-1:0] a0_13;
reg [MW-1:0] a0_14;
reg [MW-1:0] a0_15;
reg [MW-1:0] a0_16;
reg [MW-1:0] a0_17;
reg [MW-1:0] a0_18;
reg [MW-1:0] a0_19;
reg [MW-1:0] a0_20;
reg [MW-1:0] a0_21;
reg [MW-1:0] a0_22;
reg [MW-1:0] a0_23;
reg [MW-1:0] a0_24;
reg [MW-1:0] a1_0;
reg [MW-1:0] a1_1;
reg [MW-1:0] a1_2;
reg [MW-1:0] a1_3;
reg [MW-1:0] a1_4;
reg [MW-1:0] a1_5;
reg [MW-1:0] a1_6;
reg [MW-1:0] a1_7;
reg [MW-1:0] a1_8;
reg [MW-1:0] a1_9;
reg [MW-1:0] a1_10;
reg [MW-1:0] a1_11;
reg [MW-1:0] a1_12;
reg [MW-1:0] a1_13;
reg [MW-1:0] a1_14;
reg [MW-1:0] a1_15;
reg [MW-1:0] a1_16;
reg [MW-1:0] a1_17;
reg [MW-1:0] a1_18;
reg [MW-1:0] a1_19;
reg [MW-1:0] a1_20;
reg [MW-1:0] a1_21;
reg [MW-1:0] a1_22;
reg [MW-1:0] a1_23;
reg [MW-1:0] a1_24;
reg [MW-1:0] a2_0;
reg [MW-1:0] a2_1;
reg [MW-1:0] a2_2;
reg [MW-1:0] a2_3;
reg [MW-1:0] a2_4;
reg [MW-1:0] a2_5;
reg [MW-1:0] a2_6;
reg [MW-1:0] a2_7;
reg [MW-1:0] a2_8;
reg [MW-1:0] a2_9;
reg [MW-1:0] a2_10;
reg [MW-1:0] a2_11;
reg [MW-1:0] a2_12;
reg [MW-1:0] a2_13;
reg [MW-1:0] a2_14;
reg [MW-1:0] a2_15;
reg [MW-1:0] a2_16;
reg [MW-1:0] a2_17;
reg [MW-1:0] a2_18;
reg [MW-1:0] a2_19;
reg [MW-1:0] a2_20;
reg [MW-1:0] a2_21;
reg [MW-1:0] a2_22;
reg [MW-1:0] a2_23;
reg [MW-1:0] a2_24;
reg [MW-1:0] a3_0;
reg [MW-1:0] a3_1;
reg [MW-1:0] a3_2;
reg [MW-1:0] a3_3;
reg [MW-1:0] a3_4;
reg [MW-1:0] a3_5;
reg [MW-1:0] a3_6;
reg [MW-1:0] a3_7;
reg [MW-1:0] a3_8;
reg [MW-1:0] a3_9;
reg [MW-1:0] a3_10;
reg [MW-1:0] a3_11;
reg [MW-1:0] a3_12;
reg [MW-1:0] a3_13;
reg [MW-1:0] a3_14;
reg [MW-1:0] a3_15;
reg [MW-1:0] a3_16;
reg [MW-1:0] a3_17;
reg [MW-1:0] a3_18;
reg [MW-1:0] a3_19;
reg [MW-1:0] a3_20;
reg [MW-1:0] a3_21;
reg [MW-1:0] a3_22;
reg [MW-1:0] a3_23;
reg [MW-1:0] a3_24;
reg [MW-1:0] a4_0;
reg [MW-1:0] a4_1;
reg [MW-1:0] a4_2;
reg [MW-1:0] a4_3;
reg [MW-1:0] a4_4;
reg [MW-1:0] a4_5;
reg [MW-1:0] a4_6;
reg [MW-1:0] a4_7;
reg [MW-1:0] a4_8;
reg [MW-1:0] a4_9;
reg [MW-1:0] a4_10;
reg [MW-1:0] a4_11;
reg [MW-1:0] a4_12;
reg [MW-1:0] a4_13;
reg [MW-1:0] a4_14;
reg [MW-1:0] a4_16;
reg [MW-1:0] a4_17;
reg [MW-1:0] a4_18;
reg [MW-1:0] a4_19;
reg [MW-1:0] a4_20;
reg [MW-1:0] a4_21;
reg [MW-1:0] a4_22;
reg [MW-1:0] a4_23;
reg [MW-1:0] a4_24;
reg [MW-1:0] a5_1;
reg [MW-1:0] a5_2;
reg [MW-1:0] a5_3;
reg [MW-1:0] a5_4;
reg [MW-1:0] a5_5;
reg [MW-1:0] a5_6;
reg [MW-1:0] a5_7;
reg [MW-1:0] a5_8;
reg [MW-1:0] a5_9;
reg [MW-1:0] a5_10;
reg [MW-1:0] a5_11;
reg [MW-1:0] a5_12;
reg [MW-1:0] a5_13;
reg [MW-1:0] a5_14;
reg [MW-1:0] a5_16;
reg [MW-1:0] a5_17;
reg [MW-1:0] a5_18;
reg [MW-1:0] a5_19;
reg [MW-1:0] a5_20;
reg [MW-1:0] a5_21;
reg [MW-1:0] a5_22;
reg [MW-1:0] a5_23;
reg [MW-1:0] a5_24;
reg [MW-1:0] a6_1;
reg [MW-1:0] a6_2;
reg [MW-1:0] a6_3;
reg [MW-1:0] a6_4;
reg [MW-1:0] a6_5;
reg [MW-1:0] a6_6;
reg [MW-1:0] a6_7;
reg [MW-1:0] a6_8;
reg [MW-1:0] a6_9;
reg [MW-1:0] a6_10;
reg [MW-1:0] a6_11;
reg [MW-1:0] a6_12;
reg [MW-1:0] a6_13;
reg [MW-1:0] a6_14;
reg [MW-1:0] a6_16;
reg [MW-1:0] a6_17;
reg [MW-1:0] a6_18;
reg [MW-1:0] a6_19;
reg [MW-1:0] a6_20;
reg [MW-1:0] a6_21;
reg [MW-1:0] a6_22;
reg [MW-1:0] a6_23;
reg [MW-1:0] a6_24;
reg [MW-1:0] a7_1;
reg [MW-1:0] a7_2;
reg [MW-1:0] a7_3;
reg [MW-1:0] a7_4;
reg [MW-1:0] a7_5;
reg [MW-1:0] a7_6;
reg [MW-1:0] a7_7;
reg [MW-1:0] a7_8;
reg [MW-1:0] a7_9;
reg [MW-1:0] a7_10;
reg [MW-1:0] a7_11;
reg [MW-1:0] a7_12;
reg [MW-1:0] a7_13;
reg [MW-1:0] a7_14;
reg [MW-1:0] a7_16;
reg [MW-1:0] a7_17;
reg [MW-1:0] a7_18;
reg [MW-1:0] a7_19;
reg [MW-1:0] a7_20;
reg [MW-1:0] a7_21;
reg [MW-1:0] a7_22;
reg [MW-1:0] a7_23;
reg [MW-1:0] a7_24;
reg [MW-1:0] a8_1;
reg [MW-1:0] a8_2;
reg [MW-1:0] a8_3;
reg [MW-1:0] a8_4;
reg [MW-1:0] a8_5;
reg [MW-1:0] a8_6;
reg [MW-1:0] a8_7;
reg [MW-1:0] a8_8;
reg [MW-1:0] a8_9;
reg [MW-1:0] a8_10;
reg [MW-1:0] a8_11;
reg [MW-1:0] a8_12;
reg [MW-1:0] a8_13;
reg [MW-1:0] a8_14;
reg [MW-1:0] a8_16;
reg [MW-1:0] a8_17;
reg [MW-1:0] a8_18;
reg [MW-1:0] a8_19;
reg [MW-1:0] a8_20;
reg [MW-1:0] a8_21;
reg [MW-1:0] a8_22;
reg [MW-1:0] a8_23;
reg [MW-1:0] a8_24;
reg [MW-1:0] a9_1;
reg [MW-1:0] a9_2;
reg [MW-1:0] a9_3;
reg [MW-1:0] a9_4;
reg [MW-1:0] a9_5;
reg [MW-1:0] a9_6;
reg [MW-1:0] a9_7;
reg [MW-1:0] a9_8;
reg [MW-1:0] a9_9;
reg [MW-1:0] a9_10;
reg [MW-1:0] a9_11;
reg [MW-1:0] a9_12;
reg [MW-1:0] a9_13;
reg [MW-1:0] a9_14;
reg [MW-1:0] a9_16;
reg [MW-1:0] a9_17;
reg [MW-1:0] a9_18;
reg [MW-1:0] a9_19;
reg [MW-1:0] a9_20;
reg [MW-1:0] a9_21;
reg [MW-1:0] a9_22;
reg [MW-1:0] a9_23;
reg [MW-1:0] a9_24;
reg [MW-1:0] a10_1;
reg [MW-1:0] a10_2;
reg [MW-1:0] a10_3;
reg [MW-1:0] a10_4;
reg [MW-1:0] a10_5;
reg [MW-1:0] a10_6;
reg [MW-1:0] a10_7;
reg [MW-1:0] a10_8;
reg [MW-1:0] a10_9;
reg [MW-1:0] a10_10;
reg [MW-1:0] a10_11;
reg [MW-1:0] a10_12;
reg [MW-1:0] a10_13;
reg [MW-1:0] a10_14;
reg [MW-1:0] a10_16;
reg [MW-1:0] a10_17;
reg [MW-1:0] a10_18;
reg [MW-1:0] a10_19;
reg [MW-1:0] a10_20;
reg [MW-1:0] a10_21;
reg [MW-1:0] a10_22;
reg [MW-1:0] a10_23;
reg [MW-1:0] a10_24;
reg [MW-1:0] a11_1;
reg [MW-1:0] a11_2;
reg [MW-1:0] a11_3;
reg [MW-1:0] a11_4;
reg [MW-1:0] a11_5;
reg [MW-1:0] a11_6;
reg [MW-1:0] a11_7;
reg [MW-1:0] a11_8;
reg [MW-1:0] a11_9;
reg [MW-1:0] a11_10;
reg [MW-1:0] a11_11;
reg [MW-1:0] a11_12;
reg [MW-1:0] a11_13;
reg [MW-1:0] a11_14;
reg [MW-1:0] a11_16;
reg [MW-1:0] a11_17;
reg [MW-1:0] a11_18;
reg [MW-1:0] a11_19;
reg [MW-1:0] a11_20;
reg [MW-1:0] a11_21;
reg [MW-1:0] a11_22;
reg [MW-1:0] a12_1;
reg [MW-1:0] a12_2;
reg [MW-1:0] a12_3;
reg [MW-1:0] a12_4;
reg [MW-1:0] a12_5;
reg [MW-1:0] a12_6;
reg [MW-1:0] a12_7;
reg [MW-1:0] a12_8;
reg [MW-1:0] a12_9;
reg [MW-1:0] a12_10;
reg [MW-1:0] a12_11;
reg [MW-1:0] a12_12;
reg [MW-1:0] a12_13;
reg [MW-1:0] a12_14;
reg [MW-1:0] a12_16;
reg [MW-1:0] a12_17;
reg [MW-1:0] a12_18;
reg [MW-1:0] a13_1;
reg [MW-1:0] a13_2;
reg [MW-1:0] a13_3;
reg [MW-1:0] a13_4;
reg [MW-1:0] a13_5;
reg [MW-1:0] a13_6;
reg [MW-1:0] a13_7;
reg [MW-1:0] a13_8;
reg [MW-1:0] a13_9;
reg [MW-1:0] a13_10;
reg [MW-1:0] a13_11;
reg [MW-1:0] a13_12;
reg [MW-1:0] a13_13;
reg [MW-1:0] a13_14;
reg [MW-1:0] a13_16;
reg [MW-1:0] a14_1;
reg [MW-1:0] a14_2;
reg [MW-1:0] a14_3;
reg [MW-1:0] a14_4;
reg [MW-1:0] a14_5;
reg [MW-1:0] a14_6;
reg [MW-1:0] a14_7;
reg [MW-1:0] a14_8;
reg [MW-1:0] a14_9;
reg [MW-1:0] a14_10;
reg [MW-1:0] a14_11;
reg [MW-1:0] a14_12;
reg [MW-1:0] a14_13;
reg [MW-1:0] a14_14;
reg [MW-1:0] a15_2;
reg [MW-1:0] a15_3;
reg [MW-1:0] a15_4;
reg [MW-1:0] a15_5;
reg [MW-1:0] a15_6;
reg [MW-1:0] a15_7;
reg [MW-1:0] a15_8;
reg [MW-1:0] a15_9;
reg [MW-1:0] a15_10;
reg [MW-1:0] a15_11;
reg [MW-1:0] a15_12;
reg [MW-1:0] a15_13;
always @(posedge clk) begin
if (!rst_n) begin valpipe <= 0; p5_v <= 0; end else begin
valpipe <= {valpipe[14:0],m1_emit}; p5_v <= valpipe[15]; end
tag[0] <= {m1_cx,m1_cy,mwin[2][3],lwin[3],fwin[3]};
for(ii=1;ii<16;ii=ii+1) tag[ii]<=tag[ii-1];
{p5_x,p5_y,p5_raw,p5_lum,p5_flg}<=tag[15];
a0_0 <= s0_vec[0 +: MW]; mask[0] <= s0_vec[0 +: 16] != INVALID_Q4;
a0_1 <= s0_vec[16 +: MW]; mask[1] <= s0_vec[16 +: 16] != INVALID_Q4;
a0_2 <= s0_vec[32 +: MW]; mask[2] <= s0_vec[32 +: 16] != INVALID_Q4;
a0_3 <= s0_vec[48 +: MW]; mask[3] <= s0_vec[48 +: 16] != INVALID_Q4;
a0_4 <= s0_vec[64 +: MW]; mask[4] <= s0_vec[64 +: 16] != INVALID_Q4;
a0_5 <= s0_vec[80 +: MW]; mask[5] <= s0_vec[80 +: 16] != INVALID_Q4;
a0_6 <= s0_vec[96 +: MW]; mask[6] <= s0_vec[96 +: 16] != INVALID_Q4;
a0_7 <= s0_vec[112 +: MW]; mask[7] <= s0_vec[112 +: 16] != INVALID_Q4;
a0_8 <= s0_vec[128 +: MW]; mask[8] <= s0_vec[128 +: 16] != INVALID_Q4;
a0_9 <= s0_vec[144 +: MW]; mask[9] <= s0_vec[144 +: 16] != INVALID_Q4;
a0_10 <= s0_vec[160 +: MW]; mask[10] <= s0_vec[160 +: 16] != INVALID_Q4;
a0_11 <= s0_vec[176 +: MW]; mask[11] <= s0_vec[176 +: 16] != INVALID_Q4;
a0_12 <= s0_vec[192 +: MW]; mask[12] <= s0_vec[192 +: 16] != INVALID_Q4;
a0_13 <= s0_vec[208 +: MW]; mask[13] <= s0_vec[208 +: 16] != INVALID_Q4;
a0_14 <= s0_vec[224 +: MW]; mask[14] <= s0_vec[224 +: 16] != INVALID_Q4;
a0_15 <= s0_vec[240 +: MW]; mask[15] <= s0_vec[240 +: 16] != INVALID_Q4;
a0_16 <= s0_vec[256 +: MW]; mask[16] <= s0_vec[256 +: 16] != INVALID_Q4;
a0_17 <= s0_vec[272 +: MW]; mask[17] <= s0_vec[272 +: 16] != INVALID_Q4;
a0_18 <= s0_vec[288 +: MW]; mask[18] <= s0_vec[288 +: 16] != INVALID_Q4;
a0_19 <= s0_vec[304 +: MW]; mask[19] <= s0_vec[304 +: 16] != INVALID_Q4;
a0_20 <= s0_vec[320 +: MW]; mask[20] <= s0_vec[320 +: 16] != INVALID_Q4;
a0_21 <= s0_vec[336 +: MW]; mask[21] <= s0_vec[336 +: 16] != INVALID_Q4;
a0_22 <= s0_vec[352 +: MW]; mask[22] <= s0_vec[352 +: 16] != INVALID_Q4;
a0_23 <= s0_vec[368 +: MW]; mask[23] <= s0_vec[368 +: 16] != INVALID_Q4;
a0_24 <= s0_vec[384 +: MW]; mask[24] <= s0_vec[384 +: 16] != INVALID_Q4;
nrow[0] <= {2'b0,mask[0]}+{2'b0,mask[1]}+{2'b0,mask[2]}+{2'b0,mask[3]}+{2'b0,mask[4]};
nrow[1] <= {2'b0,mask[5]}+{2'b0,mask[6]}+{2'b0,mask[7]}+{2'b0,mask[8]}+{2'b0,mask[9]};
nrow[2] <= {2'b0,mask[10]}+{2'b0,mask[11]}+{2'b0,mask[12]}+{2'b0,mask[13]}+{2'b0,mask[14]};
nrow[3] <= {2'b0,mask[15]}+{2'b0,mask[16]}+{2'b0,mask[17]}+{2'b0,mask[18]}+{2'b0,mask[19]};
nrow[4] <= {2'b0,mask[20]}+{2'b0,mask[21]}+{2'b0,mask[22]}+{2'b0,mask[23]}+{2'b0,mask[24]};
na<=nrow[0]+nrow[1]; nb<=nrow[2]+nrow[3]; nc<=nrow[4];
count[3]<=na+nb+nc; for(ii=4;ii<16;ii=ii+1) count[ii]<=count[ii-1]; p5_vc<=count[15];
a1_0 <= (a0_0 < a0_1) ? a0_0 : a0_1;
a1_1 <= (a0_0 < a0_1) ? a0_1 : a0_0;
a1_2 <= (a0_2 < a0_3) ? a0_2 : a0_3;
a1_3 <= (a0_2 < a0_3) ? a0_3 : a0_2;
a1_4 <= (a0_4 < a0_5) ? a0_4 : a0_5;
a1_5 <= (a0_4 < a0_5) ? a0_5 : a0_4;
a1_6 <= (a0_6 < a0_7) ? a0_6 : a0_7;
a1_7 <= (a0_6 < a0_7) ? a0_7 : a0_6;
a1_8 <= (a0_8 < a0_9) ? a0_8 : a0_9;
a1_9 <= (a0_8 < a0_9) ? a0_9 : a0_8;
a1_10 <= (a0_10 < a0_11) ? a0_10 : a0_11;
a1_11 <= (a0_10 < a0_11) ? a0_11 : a0_10;
a1_12 <= (a0_12 < a0_13) ? a0_12 : a0_13;
a1_13 <= (a0_12 < a0_13) ? a0_13 : a0_12;
a1_14 <= (a0_14 < a0_15) ? a0_14 : a0_15;
a1_15 <= (a0_14 < a0_15) ? a0_15 : a0_14;
a1_16 <= (a0_16 < a0_17) ? a0_16 : a0_17;
a1_17 <= (a0_16 < a0_17) ? a0_17 : a0_16;
a1_18 <= (a0_18 < a0_19) ? a0_18 : a0_19;
a1_19 <= (a0_18 < a0_19) ? a0_19 : a0_18;
a1_20 <= (a0_20 < a0_21) ? a0_20 : a0_21;
a1_21 <= (a0_20 < a0_21) ? a0_21 : a0_20;
a1_22 <= (a0_22 < a0_23) ? a0_22 : a0_23;
a1_23 <= (a0_22 < a0_23) ? a0_23 : a0_22;
a1_24 <= a0_24;
a2_0 <= (a1_0 < a1_2) ? a1_0 : a1_2;
a2_1 <= (a1_1 < a1_3) ? a1_1 : a1_3;
a2_2 <= (a1_0 < a1_2) ? a1_2 : a1_0;
a2_3 <= (a1_1 < a1_3) ? a1_3 : a1_1;
a2_4 <= (a1_4 < a1_6) ? a1_4 : a1_6;
a2_5 <= (a1_5 < a1_7) ? a1_5 : a1_7;
a2_6 <= (a1_4 < a1_6) ? a1_6 : a1_4;
a2_7 <= (a1_5 < a1_7) ? a1_7 : a1_5;
a2_8 <= (a1_8 < a1_10) ? a1_8 : a1_10;
a2_9 <= (a1_9 < a1_11) ? a1_9 : a1_11;
a2_10 <= (a1_8 < a1_10) ? a1_10 : a1_8;
a2_11 <= (a1_9 < a1_11) ? a1_11 : a1_9;
a2_12 <= (a1_12 < a1_14) ? a1_12 : a1_14;
a2_13 <= (a1_13 < a1_15) ? a1_13 : a1_15;
a2_14 <= (a1_12 < a1_14) ? a1_14 : a1_12;
a2_15 <= (a1_13 < a1_15) ? a1_15 : a1_13;
a2_16 <= (a1_16 < a1_18) ? a1_16 : a1_18;
a2_17 <= (a1_17 < a1_19) ? a1_17 : a1_19;
a2_18 <= (a1_16 < a1_18) ? a1_18 : a1_16;
a2_19 <= (a1_17 < a1_19) ? a1_19 : a1_17;
a2_20 <= (a1_20 < a1_22) ? a1_20 : a1_22;
a2_21 <= (a1_21 < a1_23) ? a1_21 : a1_23;
a2_22 <= (a1_20 < a1_22) ? a1_22 : a1_20;
a2_23 <= (a1_21 < a1_23) ? a1_23 : a1_21;
a2_24 <= a1_24;
a3_0 <= (a2_0 < a2_4) ? a2_0 : a2_4;
a3_1 <= (a2_1 < a2_2) ? a2_1 : a2_2;
a3_2 <= (a2_1 < a2_2) ? a2_2 : a2_1;
a3_3 <= (a2_3 < a2_7) ? a2_3 : a2_7;
a3_4 <= (a2_0 < a2_4) ? a2_4 : a2_0;
a3_5 <= (a2_5 < a2_6) ? a2_5 : a2_6;
a3_6 <= (a2_5 < a2_6) ? a2_6 : a2_5;
a3_7 <= (a2_3 < a2_7) ? a2_7 : a2_3;
a3_8 <= (a2_8 < a2_12) ? a2_8 : a2_12;
a3_9 <= (a2_9 < a2_10) ? a2_9 : a2_10;
a3_10 <= (a2_9 < a2_10) ? a2_10 : a2_9;
a3_11 <= (a2_11 < a2_15) ? a2_11 : a2_15;
a3_12 <= (a2_8 < a2_12) ? a2_12 : a2_8;
a3_13 <= (a2_13 < a2_14) ? a2_13 : a2_14;
a3_14 <= (a2_13 < a2_14) ? a2_14 : a2_13;
a3_15 <= (a2_11 < a2_15) ? a2_15 : a2_11;
a3_16 <= (a2_16 < a2_20) ? a2_16 : a2_20;
a3_17 <= (a2_17 < a2_18) ? a2_17 : a2_18;
a3_18 <= (a2_17 < a2_18) ? a2_18 : a2_17;
a3_19 <= (a2_19 < a2_23) ? a2_19 : a2_23;
a3_20 <= (a2_16 < a2_20) ? a2_20 : a2_16;
a3_21 <= (a2_21 < a2_22) ? a2_21 : a2_22;
a3_22 <= (a2_21 < a2_22) ? a2_22 : a2_21;
a3_23 <= (a2_19 < a2_23) ? a2_23 : a2_19;
a3_24 <= a2_24;
a4_0 <= (a3_0 < a3_8) ? a3_0 : a3_8;
a4_1 <= (a3_1 < a3_5) ? a3_1 : a3_5;
a4_2 <= (a3_2 < a3_6) ? a3_2 : a3_6;
a4_3 <= a3_3;
a4_4 <= a3_4;
a4_5 <= (a3_1 < a3_5) ? a3_5 : a3_1;
a4_6 <= (a3_2 < a3_6) ? a3_6 : a3_2;
a4_7 <= (a3_7 < a3_15) ? a3_7 : a3_15;
a4_8 <= (a3_0 < a3_8) ? a3_8 : a3_0;
a4_9 <= (a3_9 < a3_13) ? a3_9 : a3_13;
a4_10 <= (a3_10 < a3_14) ? a3_10 : a3_14;
a4_11 <= a3_11;
a4_12 <= a3_12;
a4_13 <= (a3_9 < a3_13) ? a3_13 : a3_9;
a4_14 <= (a3_10 < a3_14) ? a3_14 : a3_10;
a4_16 <= (a3_16 < a3_24) ? a3_16 : a3_24;
a4_17 <= (a3_17 < a3_21) ? a3_17 : a3_21;
a4_18 <= (a3_18 < a3_22) ? a3_18 : a3_22;
a4_19 <= a3_19;
a4_20 <= a3_20;
a4_21 <= (a3_17 < a3_21) ? a3_21 : a3_17;
a4_22 <= (a3_18 < a3_22) ? a3_22 : a3_18;
a4_23 <= a3_23;
a4_24 <= (a3_16 < a3_24) ? a3_24 : a3_16;
a5_1 <= a4_1;
a5_2 <= (a4_2 < a4_4) ? a4_2 : a4_4;
a5_3 <= (a4_3 < a4_5) ? a4_3 : a4_5;
a5_4 <= (a4_2 < a4_4) ? a4_4 : a4_2;
a5_5 <= (a4_3 < a4_5) ? a4_5 : a4_3;
a5_6 <= a4_6;
a5_7 <= a4_7;
a5_8 <= a4_8;
a5_9 <= a4_9;
a5_10 <= (a4_10 < a4_12) ? a4_10 : a4_12;
a5_11 <= (a4_11 < a4_13) ? a4_11 : a4_13;
a5_12 <= (a4_10 < a4_12) ? a4_12 : a4_10;
a5_13 <= (a4_11 < a4_13) ? a4_13 : a4_11;
a5_14 <= a4_14;
a5_16 <= (a4_0 < a4_16) ? a4_16 : a4_0;
a5_17 <= a4_17;
a5_18 <= (a4_18 < a4_20) ? a4_18 : a4_20;
a5_19 <= (a4_19 < a4_21) ? a4_19 : a4_21;
a5_20 <= (a4_18 < a4_20) ? a4_20 : a4_18;
a5_21 <= (a4_19 < a4_21) ? a4_21 : a4_19;
a5_22 <= a4_22;
a5_23 <= a4_23;
a5_24 <= a4_24;
a6_1 <= (a5_1 < a5_2) ? a5_1 : a5_2;
a6_2 <= (a5_1 < a5_2) ? a5_2 : a5_1;
a6_3 <= (a5_3 < a5_4) ? a5_3 : a5_4;
a6_4 <= (a5_3 < a5_4) ? a5_4 : a5_3;
a6_5 <= (a5_5 < a5_6) ? a5_5 : a5_6;
a6_6 <= (a5_5 < a5_6) ? a5_6 : a5_5;
a6_7 <= a5_7;
a6_8 <= a5_8;
a6_9 <= (a5_9 < a5_10) ? a5_9 : a5_10;
a6_10 <= (a5_9 < a5_10) ? a5_10 : a5_9;
a6_11 <= (a5_11 < a5_12) ? a5_11 : a5_12;
a6_12 <= (a5_11 < a5_12) ? a5_12 : a5_11;
a6_13 <= (a5_13 < a5_14) ? a5_13 : a5_14;
a6_14 <= (a5_13 < a5_14) ? a5_14 : a5_13;
a6_16 <= a5_16;
a6_17 <= (a5_17 < a5_18) ? a5_17 : a5_18;
a6_18 <= (a5_17 < a5_18) ? a5_18 : a5_17;
a6_19 <= (a5_19 < a5_20) ? a5_19 : a5_20;
a6_20 <= (a5_19 < a5_20) ? a5_20 : a5_19;
a6_21 <= (a5_21 < a5_22) ? a5_21 : a5_22;
a6_22 <= (a5_21 < a5_22) ? a5_22 : a5_21;
a6_23 <= a5_23;
a6_24 <= a5_24;
a7_1 <= (a6_1 < a6_9) ? a6_1 : a6_9;
a7_2 <= (a6_2 < a6_10) ? a6_2 : a6_10;
a7_3 <= (a6_3 < a6_11) ? a6_3 : a6_11;
a7_4 <= (a6_4 < a6_12) ? a6_4 : a6_12;
a7_5 <= (a6_5 < a6_13) ? a6_5 : a6_13;
a7_6 <= (a6_6 < a6_14) ? a6_6 : a6_14;
a7_7 <= a6_7;
a7_8 <= a6_8;
a7_9 <= (a6_1 < a6_9) ? a6_9 : a6_1;
a7_10 <= (a6_2 < a6_10) ? a6_10 : a6_2;
a7_11 <= (a6_3 < a6_11) ? a6_11 : a6_3;
a7_12 <= (a6_4 < a6_12) ? a6_12 : a6_4;
a7_13 <= (a6_5 < a6_13) ? a6_13 : a6_5;
a7_14 <= (a6_6 < a6_14) ? a6_14 : a6_6;
a7_16 <= a6_16;
a7_17 <= a6_17;
a7_18 <= a6_18;
a7_19 <= (a6_19 < a6_21) ? a6_19 : a6_21;
a7_20 <= (a6_20 < a6_24) ? a6_20 : a6_24;
a7_21 <= (a6_19 < a6_21) ? a6_21 : a6_19;
a7_22 <= a6_22;
a7_23 <= a6_23;
a7_24 <= (a6_20 < a6_24) ? a6_24 : a6_20;
a8_1 <= a7_1;
a8_2 <= a7_2;
a8_3 <= a7_3;
a8_4 <= (a7_4 < a7_8) ? a7_4 : a7_8;
a8_5 <= (a7_5 < a7_9) ? a7_5 : a7_9;
a8_6 <= (a7_6 < a7_10) ? a7_6 : a7_10;
a8_7 <= (a7_7 < a7_11) ? a7_7 : a7_11;
a8_8 <= (a7_4 < a7_8) ? a7_8 : a7_4;
a8_9 <= (a7_5 < a7_9) ? a7_9 : a7_5;
a8_10 <= (a7_6 < a7_10) ? a7_10 : a7_6;
a8_11 <= (a7_7 < a7_11) ? a7_11 : a7_7;
a8_12 <= a7_12;
a8_13 <= a7_13;
a8_14 <= a7_14;
a8_16 <= a7_16;
a8_17 <= a7_17;
a8_18 <= (a7_18 < a7_20) ? a7_18 : a7_20;
a8_19 <= a7_19;
a8_20 <= (a7_18 < a7_20) ? a7_20 : a7_18;
a8_21 <= a7_21;
a8_22 <= (a7_22 < a7_24) ? a7_22 : a7_24;
a8_23 <= a7_23;
a8_24 <= (a7_22 < a7_24) ? a7_24 : a7_22;
a9_1 <= a8_1;
a9_2 <= (a8_2 < a8_4) ? a8_2 : a8_4;
a9_3 <= (a8_3 < a8_5) ? a8_3 : a8_5;
a9_4 <= (a8_2 < a8_4) ? a8_4 : a8_2;
a9_5 <= (a8_3 < a8_5) ? a8_5 : a8_3;
a9_6 <= (a8_6 < a8_8) ? a8_6 : a8_8;
a9_7 <= (a8_7 < a8_9) ? a8_7 : a8_9;
a9_8 <= (a8_6 < a8_8) ? a8_8 : a8_6;
a9_9 <= (a8_7 < a8_9) ? a8_9 : a8_7;
a9_10 <= (a8_10 < a8_12) ? a8_10 : a8_12;
a9_11 <= (a8_11 < a8_13) ? a8_11 : a8_13;
a9_12 <= (a8_10 < a8_12) ? a8_12 : a8_10;
a9_13 <= (a8_11 < a8_13) ? a8_13 : a8_11;
a9_14 <= a8_14;
a9_16 <= a8_16;
a9_17 <= (a8_17 < a8_18) ? a8_17 : a8_18;
a9_18 <= (a8_17 < a8_18) ? a8_18 : a8_17;
a9_19 <= (a8_19 < a8_20) ? a8_19 : a8_20;
a9_20 <= (a8_19 < a8_20) ? a8_20 : a8_19;
a9_21 <= (a8_21 < a8_22) ? a8_21 : a8_22;
a9_22 <= (a8_21 < a8_22) ? a8_22 : a8_21;
a9_23 <= (a8_23 < a8_24) ? a8_23 : a8_24;
a9_24 <= (a8_23 < a8_24) ? a8_24 : a8_23;
a10_1 <= (a9_1 < a9_2) ? a9_1 : a9_2;
a10_2 <= (a9_1 < a9_2) ? a9_2 : a9_1;
a10_3 <= (a9_3 < a9_4) ? a9_3 : a9_4;
a10_4 <= (a9_3 < a9_4) ? a9_4 : a9_3;
a10_5 <= (a9_5 < a9_6) ? a9_5 : a9_6;
a10_6 <= (a9_5 < a9_6) ? a9_6 : a9_5;
a10_7 <= (a9_7 < a9_8) ? a9_7 : a9_8;
a10_8 <= (a9_7 < a9_8) ? a9_8 : a9_7;
a10_9 <= (a9_9 < a9_10) ? a9_9 : a9_10;
a10_10 <= (a9_9 < a9_10) ? a9_10 : a9_9;
a10_11 <= (a9_11 < a9_12) ? a9_11 : a9_12;
a10_12 <= (a9_11 < a9_12) ? a9_12 : a9_11;
a10_13 <= (a9_13 < a9_14) ? a9_13 : a9_14;
a10_14 <= (a9_13 < a9_14) ? a9_14 : a9_13;
a10_16 <= a9_16;
a10_17 <= a9_17;
a10_18 <= a9_18;
a10_19 <= a9_19;
a10_20 <= a9_20;
a10_21 <= a9_21;
a10_22 <= a9_22;
a10_23 <= a9_23;
a10_24 <= a9_24;
a11_1 <= (a10_1 < a10_17) ? a10_1 : a10_17;
a11_2 <= (a10_2 < a10_18) ? a10_2 : a10_18;
a11_3 <= (a10_3 < a10_19) ? a10_3 : a10_19;
a11_4 <= (a10_4 < a10_20) ? a10_4 : a10_20;
a11_5 <= (a10_5 < a10_21) ? a10_5 : a10_21;
a11_6 <= (a10_6 < a10_22) ? a10_6 : a10_22;
a11_7 <= (a10_7 < a10_23) ? a10_7 : a10_23;
a11_8 <= (a10_8 < a10_24) ? a10_8 : a10_24;
a11_9 <= a10_9;
a11_10 <= a10_10;
a11_11 <= a10_11;
a11_12 <= a10_12;
a11_13 <= a10_13;
a11_14 <= a10_14;
a11_16 <= a10_16;
a11_17 <= (a10_1 < a10_17) ? a10_17 : a10_1;
a11_18 <= (a10_2 < a10_18) ? a10_18 : a10_2;
a11_19 <= (a10_3 < a10_19) ? a10_19 : a10_3;
a11_20 <= (a10_4 < a10_20) ? a10_20 : a10_4;
a11_21 <= (a10_5 < a10_21) ? a10_21 : a10_5;
a11_22 <= (a10_6 < a10_22) ? a10_22 : a10_6;
a12_1 <= a11_1;
a12_2 <= a11_2;
a12_3 <= a11_3;
a12_4 <= a11_4;
a12_5 <= a11_5;
a12_6 <= a11_6;
a12_7 <= a11_7;
a12_8 <= (a11_8 < a11_16) ? a11_8 : a11_16;
a12_9 <= (a11_9 < a11_17) ? a11_9 : a11_17;
a12_10 <= (a11_10 < a11_18) ? a11_10 : a11_18;
a12_11 <= (a11_11 < a11_19) ? a11_11 : a11_19;
a12_12 <= (a11_12 < a11_20) ? a11_12 : a11_20;
a12_13 <= (a11_13 < a11_21) ? a11_13 : a11_21;
a12_14 <= (a11_14 < a11_22) ? a11_14 : a11_22;
a12_16 <= (a11_8 < a11_16) ? a11_16 : a11_8;
a12_17 <= (a11_9 < a11_17) ? a11_17 : a11_9;
a12_18 <= (a11_10 < a11_18) ? a11_18 : a11_10;
a13_1 <= a12_1;
a13_2 <= a12_2;
a13_3 <= a12_3;
a13_4 <= (a12_4 < a12_8) ? a12_4 : a12_8;
a13_5 <= (a12_5 < a12_9) ? a12_5 : a12_9;
a13_6 <= (a12_6 < a12_10) ? a12_6 : a12_10;
a13_7 <= (a12_7 < a12_11) ? a12_7 : a12_11;
a13_8 <= (a12_4 < a12_8) ? a12_8 : a12_4;
a13_9 <= (a12_5 < a12_9) ? a12_9 : a12_5;
a13_10 <= (a12_6 < a12_10) ? a12_10 : a12_6;
a13_11 <= (a12_7 < a12_11) ? a12_11 : a12_7;
a13_12 <= (a12_12 < a12_16) ? a12_12 : a12_16;
a13_13 <= (a12_13 < a12_17) ? a12_13 : a12_17;
a13_14 <= (a12_14 < a12_18) ? a12_14 : a12_18;
a13_16 <= (a12_12 < a12_16) ? a12_16 : a12_12;
a14_1 <= a13_1;
a14_2 <= (a13_2 < a13_4) ? a13_2 : a13_4;
a14_3 <= (a13_3 < a13_5) ? a13_3 : a13_5;
a14_4 <= (a13_2 < a13_4) ? a13_4 : a13_2;
a14_5 <= (a13_3 < a13_5) ? a13_5 : a13_3;
a14_6 <= (a13_6 < a13_8) ? a13_6 : a13_8;
a14_7 <= (a13_7 < a13_9) ? a13_7 : a13_9;
a14_8 <= (a13_6 < a13_8) ? a13_8 : a13_6;
a14_9 <= (a13_7 < a13_9) ? a13_9 : a13_7;
a14_10 <= (a13_10 < a13_12) ? a13_10 : a13_12;
a14_11 <= (a13_11 < a13_13) ? a13_11 : a13_13;
a14_12 <= (a13_10 < a13_12) ? a13_12 : a13_10;
a14_13 <= (a13_11 < a13_13) ? a13_13 : a13_11;
a14_14 <= (a13_14 < a13_16) ? a13_14 : a13_16;
a15_2 <= (a14_1 < a14_2) ? a14_2 : a14_1;
a15_3 <= (a14_3 < a14_4) ? a14_3 : a14_4;
a15_4 <= (a14_3 < a14_4) ? a14_4 : a14_3;
a15_5 <= (a14_5 < a14_6) ? a14_5 : a14_6;
a15_6 <= (a14_5 < a14_6) ? a14_6 : a14_5;
a15_7 <= (a14_7 < a14_8) ? a14_7 : a14_8;
a15_8 <= (a14_7 < a14_8) ? a14_8 : a14_7;
a15_9 <= (a14_9 < a14_10) ? a14_9 : a14_10;
a15_10 <= (a14_9 < a14_10) ? a14_10 : a14_9;
a15_11 <= (a14_11 < a14_12) ? a14_11 : a14_12;
a15_12 <= (a14_11 < a14_12) ? a14_12 : a14_11;
a15_13 <= (a14_13 < a14_14) ? a14_13 : a14_14;
case(count[15][4:1])
  2: begin ma<=a15_2; mb<=a15_2; med_c<=a15_3; end
  3: begin ma<=a15_2; mb<=a15_3; med_c<=a15_4; end
  4: begin ma<=a15_3; mb<=a15_4; med_c<=a15_5; end
  5: begin ma<=a15_4; mb<=a15_5; med_c<=a15_6; end
  6: begin ma<=a15_5; mb<=a15_6; med_c<=a15_7; end
  7: begin ma<=a15_6; mb<=a15_7; med_c<=a15_8; end
  8: begin ma<=a15_7; mb<=a15_8; med_c<=a15_9; end
  9: begin ma<=a15_8; mb<=a15_9; med_c<=a15_10; end
  10: begin ma<=a15_9; mb<=a15_10; med_c<=a15_11; end
  11: begin ma<=a15_10; mb<=a15_11; med_c<=a15_12; end
  12: begin ma<=a15_11; mb<=a15_12; med_c<=a15_13; end
  default: begin ma<=0; mb<=0; med_c<=0; end
endcase
end
wire [MW+1:0] trim_sum = ma+{mb,1'b0}+med_c+2'd2;
wire [15:0] med_pick=(p5_vc>=7)?{{(16-MW){1'b0}},trim_sum[MW+1:2]}:((p5_vc>=5)?{{(16-MW){1'b0}},mb}:INVALID_Q4);
    reg [19:0] raw_inv_acc, med_inv_acc;

    always @(posedge clk) begin
        if (!rst_n) begin
            raw_inv_acc <= 20'd0; med_inv_acc <= 20'd0;
            out_valid <= 1'b0; out_sof <= 1'b0; out_eol <= 1'b0;
            out_luma <= 8'd0; out_raw_q4 <= INVALID_Q4; out_disp_q4 <= INVALID_Q4;
            out_raw_invalid_cnt <= 20'd0; out_invalid_cnt <= 20'd0;
            out_conf <= 8'd0; out_raw_ok <= 1'b0; out_med_ok <= 1'b0; out_filled <= 1'b0;
        end else begin
            out_valid <= p5_v;
            if (p5_v) begin
                out_sof     <= (p5_x == 12'd0) && (p5_y == 12'd0);
                out_eol     <= (p5_x == IMG_W - 1);
                out_luma    <= p5_lum;
                out_raw_q4  <= p5_raw;
                out_disp_q4 <= med_pick;
                out_raw_ok  <= (p5_raw   != INVALID_Q4);
                out_med_ok  <= (med_pick != INVALID_Q4);
                out_filled  <= (med_pick != INVALID_Q4) && (p5_raw == INVALID_Q4);
                out_conf    <= {1'b0, 1'b0, (p5_vc >= 5'd13), ((med_pick != INVALID_Q4) && (p5_raw == INVALID_Q4)),
                                p5_flg[1], p5_flg[0], (p5_raw != INVALID_Q4), (med_pick != INVALID_Q4)};
                if (p5_x == 12'd0 && p5_y == 12'd0) begin
                    raw_inv_acc         <= (p5_raw   == INVALID_Q4) ? 20'd1 : 20'd0;
                    med_inv_acc         <= (med_pick == INVALID_Q4) ? 20'd1 : 20'd0;
                    out_raw_invalid_cnt <= (p5_raw   == INVALID_Q4) ? 20'd1 : 20'd0;
                    out_invalid_cnt     <= (med_pick == INVALID_Q4) ? 20'd1 : 20'd0;
                end else begin
                    raw_inv_acc         <= raw_inv_acc + ((p5_raw   == INVALID_Q4) ? 20'd1 : 20'd0);
                    med_inv_acc         <= med_inv_acc + ((med_pick == INVALID_Q4) ? 20'd1 : 20'd0);
                    out_raw_invalid_cnt <= raw_inv_acc + ((p5_raw   == INVALID_Q4) ? 20'd1 : 20'd0);
                    out_invalid_cnt     <= med_inv_acc + ((med_pick == INVALID_Q4) ? 20'd1 : 20'd0);
                end
            end else begin
                out_sof <= 1'b0;
                out_eol <= 1'b0;
            end
        end
    end
endmodule
