// =============================================================================
// sgm_feedback_v5.v — OmniStereo-PG200 v5 高频簇化 5 路径水平 SGM 递推引擎 (P1.3)
//
// 时序优化 v5.1 (冲刺 PG2L200H-6 Slow 100+ MHz 全角收敛!):
//   - 4-Way 全对比锦标赛归约 min4(a,b,c,d): 将 2 级串行比较器压缩为 1 级并行比较 + 1 级 LUT6 选择!
//   - MODE_II2 = 1 (720p30 / 540p60 主力档, 严格单周期路径, 零 multicycle / 零 false_path):
//       H0 拍: 12簇x8lane 局部复制 prev_min 更新 u7 路径 + 1 级配对 min2 -> 寄存 h0_vec & h0_min2[0..47]
//       H1 拍: 48 -> 12 -> 3 -> 1 仅 3 级 min4/min3 归约 (~5ns!) -> 锁存 prev_vec & 12簇 prev_min_rep!
//   - MODE_II2 = 0 (720p60 II=1 冲刺模式):
//       从已寄存 L_reg 并行启动邻域 h[d] 与 4-way min4 归约树 (4 级替代 7 级!), 最后合并输出!
// =============================================================================
module sgm_feedback_v5 #(
    parameter DMAX     = 96,
    parameter P1       = 8,
    parameter P2_BASE  = 44,
    parameter P2_MIN   = 12,
    parameter MODE_II2 = 1
)(
    input  wire              clk,
    input  wire              rst_n,

    input  wire              in_valid,
    input  wire              in_row_start,
    input  wire [7:0]        in_luma,
    input  wire [DMAX*6-1:0] in_cost_vec,
    output wire              in_ready,

    output reg               out_valid,
    output reg  [DMAX*7-1:0] out_path_vec
);
    localparam integer PW      = 7;
    localparam integer N_CLUST = (DMAX + 7) / 8; // 12 clusters for D96
    localparam integer N_PAIR  = (DMAX + 1) / 2; // 48 pairs for D96

    function [6:0] calc_p2;
        input [7:0] c_i;
        input [7:0] p_i;
        reg [7:0] grad;
        reg [6:0] grad_half, diff;
        begin
            grad      = (c_i >= p_i) ? (c_i - p_i) : (p_i - c_i);
            grad_half = grad[7:1];
            if (grad_half >= P2_BASE[6:0])
                calc_p2 = P2_MIN[6:0];
            else begin
                diff    = P2_BASE[6:0] - grad_half;
                calc_p2 = (diff < P2_MIN[6:0]) ? P2_MIN[6:0] : diff;
            end
        end
    endfunction

    // 1-level all-pairs 3-way tournament minimum
    function [6:0] min3_t;
        input [6:0] a, b, c;
        reg ab, ac, bc;
        begin
            ab = (a <= b);
            ac = (a <= c);
            bc = (b <= c);
            if      (ab && ac)  min3_t = a;
            else if (!ab && bc) min3_t = b;
            else                min3_t = c;
        end
    endfunction

    // 1-level all-pairs 4-way tournament minimum (cuts 2 binary levels to 1!)
    function [6:0] min4_t;
        input [6:0] a, b, c, d;
        reg ab, ac, ad, bc, bd, cd;
        begin
            ab = (a <= b); ac = (a <= c); ad = (a <= d);
            bc = (b <= c); bd = (b <= d); cd = (c <= d);
            if      (ab && ac && ad)  min4_t = a;
            else if (!ab && bc && bd) min4_t = b;
            else if (!ac && !bc && cd) min4_t = c;
            else                      min4_t = d;
        end
    endfunction

    // Reduce up to 64 pairs -> 16 -> 4 -> 1 in ONLY 3 tournament levels!
    function [6:0] pair_min_3lvl;
        input [N_PAIR*7-1:0] pvec;
        reg [6:0] s1 [0:15];
        reg [6:0] s2 [0:3];
        reg [6:0] x0, x1, x2, x3;
        integer i, base;
        begin
            for (i = 0; i < 16; i = i + 1) begin
                base = i * 4;
                x0 = (base + 0 < N_PAIR) ? pvec[(base+0)*7 +: 7] : 7'd127;
                x1 = (base + 1 < N_PAIR) ? pvec[(base+1)*7 +: 7] : 7'd127;
                x2 = (base + 2 < N_PAIR) ? pvec[(base+2)*7 +: 7] : 7'd127;
                x3 = (base + 3 < N_PAIR) ? pvec[(base+3)*7 +: 7] : 7'd127;
                s1[i] = min4_t(x0, x1, x2, x3);
            end
            for (i = 0; i < 4; i = i + 1) begin
                s2[i] = min4_t(s1[i*4+0], s1[i*4+1], s1[i*4+2], s1[i*4+3]);
            end
            pair_min_3lvl = min4_t(s2[0], s2[1], s2[2], s2[3]);
        end
    endfunction

    // Pairwise min2 reduction (1 level, executed at end of H0 to rebalance H0/H1!)
    function [N_PAIR*7-1:0] vec_to_pairs;
        input [DMAX*PW-1:0] vec;
        integer p;
        reg [6:0] a, b;
        begin
            for (p = 0; p < N_PAIR; p = p + 1) begin
                a = vec[(2*p)*PW +: PW];
                b = ((2*p + 1) < DMAX) ? vec[(2*p + 1)*PW +: PW] : 7'd127;
                vec_to_pairs[p*7 +: 7] = (a < b) ? a : b;
            end
        end
    endfunction

    // 4-way 1-level tournament inside step_clustered too!
    function [DMAX*PW-1:0] step_clustered;
        input                   row_start;
        input [DMAX*6-1:0]      cost_v;
        input [DMAX*PW-1:0]     prev_v;
        input [N_CLUST*7-1:0]   pmin_rep;
        input [6:0]             p2_v;
        integer cl, ln, d;
        reg [6:0] pm_c, mp2_c, cv_d, c0, c1, c2, best, diff_m;
        begin
            for (cl = 0; cl < N_CLUST; cl = cl + 1) begin
                pm_c  = pmin_rep[cl*7 +: 7];
                mp2_c = pm_c + p2_v;
                for (ln = 0; ln < 8; ln = ln + 1) begin
                    d = cl * 8 + ln;
                    if (d < DMAX) begin
                        cv_d = {1'b0, cost_v[d*6 +: 6]};
                        if (row_start) begin
                            step_clustered[d*PW +: PW] = cv_d;
                        end else begin
                            c0   = prev_v[d*PW +: PW];
                            c1   = (d > 0)        ? (prev_v[(d-1)*PW +: PW] + P1[6:0]) : 7'd127;
                            c2   = (d < DMAX - 1) ? (prev_v[(d+1)*PW +: PW] + P1[6:0]) : 7'd127;
                            best = min4_t(c0, c1, c2, mp2_c);
                            diff_m = best - pm_c;
                            step_clustered[d*PW +: PW] = cv_d + diff_m;
                        end
                    end
                end
            end
        end
    endfunction

    function [DMAX*PW-1:0] neighbor_min3;
        input [DMAX*PW-1:0] vec;
        integer d;
        reg [6:0] c0, c1, c2;
        begin
            for (d = 0; d < DMAX; d = d + 1) begin
                c0 = vec[d*PW +: PW];
                c1 = (d > 0)        ? (vec[(d-1)*PW +: PW] + P1[6:0]) : 7'd127;
                c2 = (d < DMAX - 1) ? (vec[(d+1)*PW +: PW] + P1[6:0]) : 7'd127;
                neighbor_min3[d*PW +: PW] = min3_t(c0, c1, c2);
            end
        end
    endfunction

    function [DMAX*PW-1:0] merge_par_hm;
        input               row_start;
        input [DMAX*6-1:0]  cost_v;
        input [DMAX*PW-1:0] h_v;
        input [6:0]         m_v;
        input [6:0]         p2_v;
        integer d;
        reg [6:0] mp2, best, diff_m, cv_d, hd;
        begin
            mp2 = m_v + p2_v;
            for (d = 0; d < DMAX; d = d + 1) begin
                cv_d = {1'b0, cost_v[d*6 +: 6]};
                if (row_start) begin
                    merge_par_hm[d*PW +: PW] = cv_d;
                end else begin
                    hd     = h_v[d*PW +: PW];
                    best   = (hd < mp2) ? hd : mp2;
                    diff_m = best - m_v;
                    merge_par_hm[d*PW +: PW] = cv_d + diff_m;
                end
            end
        end
    endfunction

    generate
        if (MODE_II2 != 0) begin : gen_ii2
            // =================================================================
            // MODE_II2 = 1: Balanced 2-phase single-cycle H0 (update+min2) + H1 (3-lvl min4)
            // =================================================================
            reg               h1_busy;
            reg [7:0]         prev_luma;
            (* syn_preserve = 1 *) reg [DMAX*PW-1:0]   prev_vec;
            (* syn_preserve = 1 *) reg [N_CLUST*7-1:0] prev_min_rep;
            (* syn_preserve = 1 *) reg [DMAX*PW-1:0]   h0_vec;
            (* syn_preserve = 1 *) reg [N_PAIR*7-1:0]  h0_pairs;

            assign in_ready = !h1_busy;
            wire fire_h0 = in_valid && !h1_busy;

            wire [6:0]          p2_w      = calc_p2(in_luma, prev_luma);
            wire [DMAX*PW-1:0]  next_l_w  = step_clustered(in_row_start, in_cost_vec, prev_vec, prev_min_rep, p2_w);
            wire [N_PAIR*7-1:0] next_p_w  = vec_to_pairs(next_l_w);
            wire [6:0]          g_min_w   = pair_min_3lvl(h0_pairs);

            integer cl;
            always @(posedge clk) begin
                if (!rst_n) begin
                    h1_busy      <= 1'b0;
                    prev_luma    <= 8'd0;
                    prev_vec     <= {DMAX*PW{1'b0}};
                    prev_min_rep <= {N_CLUST*7{1'b0}};
                    h0_vec       <= {DMAX*PW{1'b0}};
                    h0_pairs     <= {N_PAIR*7{1'b0}};
                    out_valid    <= 1'b0;
                    out_path_vec <= {DMAX*PW{1'b0}};
                end else begin
                    out_valid <= 1'b0;
                    if (fire_h0) begin
                        h0_vec    <= next_l_w;
                        h0_pairs  <= next_p_w;
                        prev_luma <= in_luma;
                        h1_busy   <= 1'b1;
                    end else if (h1_busy) begin
                        h1_busy      <= 1'b0;
                        prev_vec     <= h0_vec;
                        out_path_vec <= h0_vec;
                        out_valid    <= 1'b1;
                        for (cl = 0; cl < N_CLUST; cl = cl + 1)
                            prev_min_rep[cl*7 +: 7] <= g_min_w;
                    end
                end
            end
        end else begin : gen_ii1
            // =================================================================
            // MODE_II2 = 0: II=1 Parallel h[d] & 4-way tournament m reduction from L_reg!
            // =================================================================
            assign in_ready = 1'b1;

            reg [7:0]         prev_luma;
            (* syn_preserve = 1 *) reg [DMAX*PW-1:0] l_reg;

            wire [6:0]          p2_w     = calc_p2(in_luma, prev_luma);
            wire [DMAX*PW-1:0]  h_vec_w  = neighbor_min3(l_reg);
            wire [N_PAIR*7-1:0] l_pair_w = vec_to_pairs(l_reg);
            wire [6:0]          m_par_w  = pair_min_3lvl(l_pair_w);
            wire [DMAX*PW-1:0]  next_l_w = merge_par_hm(in_row_start, in_cost_vec, h_vec_w, m_par_w, p2_w);

            always @(posedge clk) begin
                if (!rst_n) begin
                    prev_luma    <= 8'd0;
                    l_reg        <= {DMAX*PW{1'b0}};
                    out_valid    <= 1'b0;
                    out_path_vec <= {DMAX*PW{1'b0}};
                end else begin
                    out_valid <= in_valid;
                    if (in_valid) begin
                        prev_luma    <= in_luma;
                        l_reg        <= next_l_w;
                        out_path_vec <= next_l_w;
                    end
                end
            end
        end
    endgenerate
endmodule
