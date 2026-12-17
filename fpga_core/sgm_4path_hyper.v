// =============================================================================
// sgm_4path_hyper.v — HyperStereo-PG200: 7-bit BRAM 折叠高动态 Edge-Aware 4 路径 SGM
//
// 极致硬件特性:
//   - 输入 6-bit 梯度融合 AD-Census 代价 (0..63), P1=8, P2_BASE=44, P2_MIN=12
//   - 每路径 Lr ∈ [0, 107] 装入 7-bit (PW=7, 永不饱和截断):
//       720P(1280px) x 128 级 x 3 行仅需 ~96 / 415 块 36K BRAM (23.1%!)
//   - 4 路径总和 S_total ∈ [0, 428] 输出 9-bit (SW=9), 供等角无锁死亚像素精确插值
//   - 平衡二叉树 min_vec_tree + 1D BRAM 模板 (Zero Sdm-2010)
//   - 严格逐比特对齐 sim_python/stereo_golden.py::sgm_4path_7bit_hyper_fixed
// =============================================================================
module sgm_4path_hyper #(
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
    output reg  [DMAX*9-1:0]      out_s_vec
);
    localparam PW = 7;

    reg [11:0] cur_x, cur_y;
    wire [11:0] x_eff = (in_valid && in_sof) ? 12'd0 : cur_x;
    wire [11:0] y_eff = (in_valid && in_sof) ? 12'd0 : cur_y;

    (* syn_ramstyle = "block_ram" *) reg [7:0]         prev_row_luma [0:IMG_W-1];
    (* syn_ramstyle = "block_ram" *) reg [DMAX*PW-1:0] ul_row        [0:IMG_W-1];
    (* syn_ramstyle = "block_ram" *) reg [DMAX*PW-1:0] u_row         [0:IMG_W-1];
    (* syn_ramstyle = "block_ram" *) reg [DMAX*PW-1:0] ur_row        [0:IMG_W-1];

    reg [7:0]         prev_pix_luma;
    reg [7:0]         ul_luma_hold;
    reg [DMAX*PW-1:0] l_prev_vec;
    reg [DMAX*PW-1:0] ul_prev_hold;

    function [PW-1:0] min_vec_tree;
        input [DMAX*PW-1:0] vec;
        reg [PW-1:0] lvl [0:127];
        integer i, stride;
        begin
            for (i = 0; i < 128; i = i + 1) begin
                if (i < DMAX)
                    lvl[i] = vec[i*PW +: PW];
                else
                    lvl[i] = {PW{1'b1}};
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

    function [DMAX*PW-1:0] sgm_step_7b;
        input [DMAX*6-1:0]  cost_v;
        input [DMAX*PW-1:0] prev_v;
        input [6:0]         p2_eff;
        integer d;
        reg [PW-1:0] p_min;
        reg [8:0] cand0, cand1, cand2, cand3, best, upd;
        reg [6:0] cv_d;
        begin
            p_min = min_vec_tree(prev_v);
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
                sgm_step_7b[d*PW +: PW] = (upd > 9'd127) ? 7'd127 : upd[PW-1:0];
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
        reg [6:0] grad_half;
        reg [6:0] diff;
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

    wire [DMAX*PW-1:0] ul_prev_r = (x_eff > 0)         ? ul_prev_hold : {DMAX*PW{1'b0}};
    wire [DMAX*PW-1:0] u_prev_r  = u_row[x_eff];
    wire [DMAX*PW-1:0] ur_prev_r = (x_eff < IMG_W - 1) ? ur_row[x_eff + 1] : {DMAX*PW{1'b0}};

    wire [7:0] ul_luma_r = (x_eff > 0)         ? ul_luma_hold : 8'd0;
    wire [7:0] u_luma_r  = prev_row_luma[x_eff];
    wire [7:0] ur_luma_r = (x_eff < IMG_W - 1) ? prev_row_luma[x_eff + 1] : 8'd0;

    wire [6:0] p2_l  = calc_p2_7b(in_luma, prev_pix_luma);
    wire [6:0] p2_ul = calc_p2_7b(in_luma, ul_luma_r);
    wire [6:0] p2_u  = calc_p2_7b(in_luma, u_luma_r);
    wire [6:0] p2_ur = calc_p2_7b(in_luma, ur_luma_r);

    wire [DMAX*PW-1:0] cur_l_w  = (x_eff == 0)                   ? cost6_to_path7(in_cost_vec) : sgm_step_7b(in_cost_vec, l_prev_vec, p2_l);
    wire [DMAX*PW-1:0] cur_ul_w = (y_eff == 0 || x_eff == 0)     ? cost6_to_path7(in_cost_vec) : sgm_step_7b(in_cost_vec, ul_prev_r,  p2_ul);
    wire [DMAX*PW-1:0] cur_u_w  = (y_eff == 0)                   ? cost6_to_path7(in_cost_vec) : sgm_step_7b(in_cost_vec, u_prev_r,   p2_u);
    wire [DMAX*PW-1:0] cur_ur_w = (y_eff == 0 || x_eff == IMG_W-1)? cost6_to_path7(in_cost_vec) : sgm_step_7b(in_cost_vec, ur_prev_r,  p2_ur);

    integer d_i;
    reg [8:0] sum4_a, sum4_b;
    always @(posedge clk) begin
        if (!rst_n) begin
            cur_x <= 12'd0; cur_y <= 12'd0;
            prev_pix_luma <= 8'd0; ul_luma_hold <= 8'd0;
            l_prev_vec <= {DMAX*PW{1'b0}}; ul_prev_hold <= {DMAX*PW{1'b0}};
            out_valid <= 1'b0; out_sof <= 1'b0; out_eol <= 1'b0;
            out_luma <= 8'd0; out_s_vec <= {DMAX*9{1'b0}};
        end else if (in_valid) begin
            ul_luma_hold         <= prev_row_luma[x_eff];
            ul_prev_hold         <= ul_row[x_eff];
            prev_pix_luma        <= in_luma;
            l_prev_vec           <= cur_l_w;
            prev_row_luma[x_eff] <= in_luma;
            ul_row[x_eff]        <= cur_ul_w;
            u_row[x_eff]         <= cur_u_w;
            ur_row[x_eff]        <= cur_ur_w;

            out_valid <= 1'b1;
            out_sof   <= (x_eff == 12'd0) && (y_eff == 12'd0);
            out_eol   <= (x_eff == IMG_W - 1);
            out_luma  <= in_luma;

            for (d_i = 0; d_i < DMAX; d_i = d_i + 1) begin
                sum4_a = {2'b00, cur_l_w[d_i*PW +: PW]} + {2'b00, cur_ul_w[d_i*PW +: PW]};
                sum4_b = {2'b00, cur_u_w[d_i*PW +: PW]} + {2'b00, cur_ur_w[d_i*PW +: PW]};
                out_s_vec[d_i*9 +: 9] <= sum4_a + sum4_b;
            end

            if (x_eff == IMG_W - 1) begin
                cur_x <= 12'd0;
                cur_y <= (y_eff == IMG_H - 1) ? 12'd0 : (y_eff + 12'd1);
            end else begin
                cur_x <= x_eff + 12'd1;
                cur_y <= y_eff;
            end
        end else begin
            out_valid <= 1'b0;
            out_sof   <= 1'b0;
            out_eol   <= 1'b0;
        end
    end
endmodule
