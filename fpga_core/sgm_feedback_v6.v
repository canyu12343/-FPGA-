// =============================================================================
// sgm_feedback_v6.v — OmniStereo-PG200 v6 P1 预计算 P2 簇化高频 5 路径水平 SGM 递推引擎
//
// 针对 v5.2 seed3 违例路径 (u_swap.out_data -> u_fb_bwd/h0_pairs, -0.079ns) 精准切刀:
//   - P2 梯度惩罚与 12 簇扇出复制移至上游 swap 出口预计算级 (in_p2_rep[N_CLUST*7-1:0] 为纯 FF 驱动!),
//     H0 阶段彻底剥离 |ΔY| 减法/限幅与长距离跨块布线!
//   - 保持 D96 全并行、精确 u7 递推数学等价性 (零近似、零 multicycle、零 false_path):
//       MODE_II2 = 1 (720p30 / 540p60 主力):
//         H0: 12 簇独立消费局部 prev_min_rep[cl] & in_p2_rep[cl] -> min4_t + 1 级 min2 -> h0_vec / h0_pairs
//         H1: 48->16->4->1 3 级 min4 锦标赛归约 -> 12 簇 prev_min_rep & prev_vec
//       MODE_II2 = 0 (720p60 II=1 冲刺):
//         从已寄存 l_reg 并行启动邻域 min3 h[d] 与 4-way min4 全局归约 m_par,
//         与预计算 in_p2_rep[cl] 合并输出 -> 与 MODE_II2=1 逐比特 0 误差等价!
// =============================================================================
module sgm_feedback_v6 #(
    parameter DMAX     = 96,
    parameter P1       = 8,
    parameter P2_BASE  = 44,
    parameter P2_MIN   = 12,
    parameter MODE_II2 = 1,
    parameter PARALLEL_CAP = 1,
    parameter ONEHOT_MIN = 1,
    parameter FAST96 = 1,
    parameter MIN_CACHE = 0
)(
    input  wire                        clk,
    input  wire                        rst_n,

    input  wire                        in_valid,
    input  wire                        in_row_start,
    input  wire [((DMAX+7)/8)*7-1:0]   in_p2_rep,   // Pre-computed, cluster-replicated registered P2!
    input  wire [DMAX*6-1:0]           in_cost_vec,
    output wire                        in_ready,

    output reg                         out_valid,
    output reg  [DMAX*7-1:0]           out_path_vec
);
    localparam integer PW      = 7;
    localparam integer N_CLUST = (DMAX + 7) / 8;
    localparam integer N_PAIR  = (DMAX + 1) / 2;

    function [6:0] min3_t;
        input [6:0] a, b, c;
        reg ab, ac, bc;
        begin
            ab = (a <= b); ac = (a <= c); bc = (b <= c);
            if      (ab && ac)  min3_t = a;
            else if (!ab && bc) min3_t = b;
            else                min3_t = c;
        end
    endfunction

    function [6:0] min4_t;
        input [6:0] a, b, c, d;
        reg ab, ac, ad, bc, bd, cd;
        begin
            ab = (a <= b); ac = (a <= c); ad = (a <= d);
            bc = (b <= c); bd = (b <= d); cd = (c <= d);
            // Equal elements use the lower index. Independent selects let
            // the mapper combine terms without a priority mux chain.
            if (ONEHOT_MIN && !MODE_II2)
                min4_t = ({7{ab && ac && ad}} & a) |
                         ({7{!ab && bc && bd}} & b) |
                         ({7{!ac && !bc && cd}} & c) |
                         ({7{!ad && !bd && !cd}} & d);
            else if (ab && ac && ad)  min4_t = a;
            else if (!ab && bc && bd) min4_t = b;
            else if (!ac && !bc && cd) min4_t = c;
            else                      min4_t = d;
        end
    endfunction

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
            for (i = 0; i < 4; i = i + 1)
                s2[i] = min4_t(s1[i*4+0], s1[i*4+1], s1[i*4+2], s1[i*4+3]);
            pair_min_3lvl = min4_t(s2[0], s2[1], s2[2], s2[3]);
        end
    endfunction

    // V8 D96: 96 -> 24 -> 6 -> 1. Last six compare simultaneously.
    // The previous winner has zero penalty, so min(next) <= max(C)=63.
    // Saturating only subtree minima preserves the global minimum exactly.
    function [6:0] min96;
        input [671:0] v;
        reg [6:0] t [0:23];
        reg [5:0] u [0:5];
        reg [6:0] m;
        reg [5:0] y;
        reg win;
        integer i,j;
        begin
            for(i=0;i<24;i=i+1)
                t[i]=min4_t(v[28*i+:7],v[28*i+7+:7],v[28*i+14+:7],v[28*i+21+:7]);
            for(i=0;i<6;i=i+1) begin
                m=min4_t(t[4*i],t[4*i+1],t[4*i+2],t[4*i+3]);
                u[i]=m[6] ? 6'd63 : m[5:0];
            end
            y=0;
            for(i=0;i<6;i=i+1) begin
                win=1;
                for(j=0;j<6;j=j+1)
                    if(i!=j) win=win && (u[i]<=u[j]);
                y=y | ({6{win}} & u[i]);
            end
            min96={1'b0,y};
        end
    endfunction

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

    // Clustered H0 step: each cluster uses its OWN local prev_min_rep[cl] and in_p2_rep[cl]!
    function [DMAX*PW-1:0] step_clustered_p2rep;
        input                   row_start;
        input [DMAX*6-1:0]      cost_v;
        input [DMAX*PW-1:0]     prev_v;
        input [N_CLUST*7-1:0]   pmin_rep;
        input [N_CLUST*7-1:0]   p2_rep;
        integer cl, ln, d;
        reg [6:0] pm_c, p2_c, mp2_c, cv_d, c0, c1, c2, best, diff_m;
        begin
            for (cl = 0; cl < N_CLUST; cl = cl + 1) begin
                pm_c  = pmin_rep[cl*7 +: 7];
                p2_c  = p2_rep[cl*7 +: 7];
                mp2_c = pm_c + p2_c;
                for (ln = 0; ln < 8; ln = ln + 1) begin
                    d = cl * 8 + ln;
                    if (d < DMAX) begin
                        cv_d = {1'b0, cost_v[d*6 +: 6]};
                        if (row_start) begin
                            step_clustered_p2rep[d*PW +: PW] = cv_d;
                        end else begin
                            c0     = prev_v[d*PW +: PW];
                            c1     = (d > 0)        ? (prev_v[(d-1)*PW +: PW] + P1[6:0]) : 7'd127;
                            c2     = (d < DMAX - 1) ? (prev_v[(d+1)*PW +: PW] + P1[6:0]) : 7'd127;
                            best   = min4_t(c0, c1, c2, mp2_c);
                            diff_m = best - pm_c;
                            step_clustered_p2rep[d*PW +: PW] = cv_d + diff_m;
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

    function [DMAX*PW-1:0] merge_par_hm_p2rep;
        input                   row_start;
        input [DMAX*6-1:0]      cost_v;
        input [DMAX*PW-1:0]     h_v;
        input [6:0]             m_v;
        input [N_CLUST*7-1:0]   p2_rep;
        integer cl, ln, d;
        reg [6:0] cv_d;
        reg [7:0] sum_h, sum_cap, normalized, threshold;
        reg cap;
        begin
            for (cl = 0; cl < N_CLUST; cl = cl + 1) begin

                for (ln = 0; ln < 8; ln = ln + 1) begin
                    d = cl * 8 + ln;
                    if (d < DMAX) begin
                        cv_d = {1'b0, cost_v[d*6 +: 6]};
                        if (row_start) begin
                            merge_par_hm_p2rep[d*PW +: PW] = cv_d;
                        end else begin
                            // h >= m. C+h needs eight bits. The cap is
                            // at most 63+44, so only the selected result narrows.
                            sum_h = {1'b0,cv_d} + {1'b0,h_v[d*PW +: PW]};
                            sum_cap = {1'b0,cv_d} + {1'b0,p2_rep[cl*7 +: 7]};
                            normalized = sum_h - {1'b0,m_v};
                            // Compare h-P2 to m in parallel with the final
                            // subtraction. Underflow in h-P2 disables the cap.
                            threshold = {1'b0,h_v[d*PW +: PW]} - {1'b0,p2_rep[cl*7 +: 7]};
                            cap = PARALLEL_CAP ? (!threshold[7] && threshold[6:0]>=m_v)
                                               : (normalized >= sum_cap);
                            merge_par_hm_p2rep[d*PW +: PW] =
                                cap ? sum_cap[6:0] : normalized[6:0];
                        end
                    end
                end
            end
        end
    endfunction

    generate
        if (MODE_II2 != 0) begin : gen_ii2
            reg h1_busy;
            (* syn_preserve = 1 *) reg [DMAX*PW-1:0]   prev_vec;
            (* syn_preserve = 1 *) reg [N_CLUST*7-1:0] prev_min_rep;
            (* syn_preserve = 1 *) reg [DMAX*PW-1:0]   h0_vec;
            (* syn_preserve = 1 *) reg [N_PAIR*7-1:0]  h0_pairs;

            assign in_ready = !h1_busy;
            wire fire_h0 = in_valid && !h1_busy;

            wire [DMAX*PW-1:0]  next_l_w = step_clustered_p2rep(in_row_start, in_cost_vec, prev_vec, prev_min_rep, in_p2_rep);
            wire [N_PAIR*7-1:0] next_p_w = vec_to_pairs(next_l_w);
            wire [6:0]          g_min_w  = pair_min_3lvl(h0_pairs);

            integer cl;
            always @(posedge clk) begin
                if (!rst_n) begin
                    h1_busy      <= 1'b0;
                    prev_vec     <= {DMAX*PW{1'b0}};
                    prev_min_rep <= {N_CLUST*7{1'b0}};
                    h0_vec       <= {DMAX*PW{1'b0}};
                    h0_pairs     <= {N_PAIR*7{1'b0}};
                    out_valid    <= 1'b0;
                    out_path_vec <= {DMAX*PW{1'b0}};
                end else begin
                    out_valid <= 1'b0;
                    if (fire_h0) begin
                        h0_vec   <= next_l_w;
                        h0_pairs <= next_p_w;
                        h1_busy  <= 1'b1;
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
            assign in_ready = 1'b1;

            wire [DMAX*PW-1:0] l_reg = out_path_vec;

            wire [DMAX*PW-1:0]  h_vec_w  = neighbor_min3(l_reg);
            wire [N_PAIR*7-1:0] l_pair_w = vec_to_pairs(l_reg);
            wire [6:0] m_par_w;
            if (MIN_CACHE && DMAX==96 && P1==8 && P2_BASE<=44) begin : cache
                sgm_min_cache_v9 aux(clk,rst_n,in_valid,in_row_start,
                    in_cost_vec,h_vec_w,in_p2_rep,m_par_w);
            end else begin : original
                assign m_par_w=(FAST96 && DMAX==96) ? min96(l_reg) : pair_min_3lvl(l_pair_w);
            end
            wire [DMAX*PW-1:0]  next_l_w = merge_par_hm_p2rep(in_row_start, in_cost_vec, h_vec_w, m_par_w, in_p2_rep);

            always @(posedge clk) begin
                if (!rst_n) begin
                    out_valid    <= 1'b0;
                    out_path_vec <= {DMAX*PW{1'b0}};
                end else begin
                    out_valid <= in_valid;
                    if (in_valid) begin
                        out_path_vec <= next_l_w;
                    end
                end
            end
        end
    endgenerate
endmodule
