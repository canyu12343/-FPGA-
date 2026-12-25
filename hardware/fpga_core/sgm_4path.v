// =============================================================================
// sgm_4path.v — 成员 B: Phase 2B Edge-Aware 4 路径单遍流式 SGM 聚合核心
//
// 严格对齐 sim_python/stereo_golden.py::sgm_4path_streaming_fixed:
//   - 4 条因果扫描路径并行推进: 0° (Left), 45° (Up-Left), 90° (Up), 135° (Up-Right)
//   - 单遍全流式处理，无需多遍扫描或回写帧存，端到端延迟仅 1 个时钟周期
//   - Edge-Aware 惩罚项: P1=8, P2_eff = max(P2_MIN=12, P2_BASE=48 - |I_curr - I_prev|)
//   - 路径归一化 Lr ∈ [0, 111] (7-bit), 总和 S_total ∈ [0, 444] (每视差 10-bit 打包输出)
// =============================================================================
module sgm_4path #(
    parameter IMG_W   = 640,
    parameter IMG_H   = 480,
    parameter DMAX    = 128,
    parameter P1      = 8,
    parameter P2_BASE = 48,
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
    output reg  [DMAX*10-1:0]     out_s_vec
);
    // 每条路径每视差位宽 7-bit (最大值 63 + 48 = 111 <= 127)
    localparam PW = 7;

    reg [11:0] cur_x, cur_y;
    wire [11:0] x_eff = (in_valid && in_sof) ? 12'd0 : cur_x;
    wire [11:0] y_eff = (in_valid && in_sof) ? 12'd0 : cur_y;

    // 上一行亮度与 UL/U/UR 路径行缓存 (用 1 拍 hold 寄存器消除 UL 向左 x-1 读写的同行覆盖冲突)
    reg [7:0]         prev_row_luma [0:IMG_W-1];
    reg [7:0]         prev_pix_luma;
    reg [7:0]         ul_luma_hold;
    reg [DMAX*PW-1:0] l_prev_vec;
    reg [DMAX*PW-1:0] ul_prev_hold;
    reg [DMAX*PW-1:0] ul_row [0:IMG_W-1];
    reg [DMAX*PW-1:0] u_row  [0:IMG_W-1];
    reg [DMAX*PW-1:0] ur_row [0:IMG_W-1];

    // 通用 SGM 一维路径递推计算函数 (返回拼接向量 DMAX*7b)
    function [DMAX*PW-1:0] sgm_step_vec;
        input [DMAX*6-1:0]  cost_v;
        input [DMAX*PW-1:0] prev_v;
        input [6:0]         p2_eff;
        integer d;
        reg [6:0] p_min;
        reg [8:0] cand0, cand1, cand2, cand3, best, upd;
        reg [6:0] pv_d, cv_d;
        begin
            p_min = 7'd127;
            for (d = 0; d < DMAX; d = d + 1) begin
                pv_d = prev_v[d*PW +: PW];
                if (pv_d < p_min) p_min = pv_d;
            end
            cand3 = {2'b00, p_min} + {2'b00, p2_eff};
            for (d = 0; d < DMAX; d = d + 1) begin
                cv_d  = {1'b0, cost_v[d*6 +: 6]};
                cand0 = {2'b00, prev_v[d*PW +: PW]};
                cand1 = (d > 0)        ? ({2'b00, prev_v[(d-1)*PW +: PW]} + P1[8:0]) : 9'd511;
                cand2 = (d < DMAX - 1) ? ({2'b00, prev_v[(d+1)*PW +: PW]} + P1[8:0]) : 9'd511;
                best  = cand0;
                if (cand1 < best) best = cand1;
                if (cand2 < best) best = cand2;
                if (cand3 < best) best = cand3;
                upd = {2'b00, cv_d} + best - {2'b00, p_min};
                sgm_step_vec[d*PW +: PW] = upd[PW-1:0];
            end
        end
    endfunction

    function [DMAX*PW-1:0] cost_to_path;
        input [DMAX*6-1:0] cost_v;
        integer d;
        begin
            for (d = 0; d < DMAX; d = d + 1)
                cost_to_path[d*PW +: PW] = {1'b0, cost_v[d*6 +: 6]};
        end
    endfunction

    function [6:0] calc_p2_eff;
        input [7:0] c_i;
        input [7:0] p_i;
        reg [7:0] grad;
        reg [7:0] diff;
        begin
            grad = (c_i >= p_i) ? (c_i - p_i) : (p_i - c_i);
            if (grad >= P2_BASE[7:0])
                calc_p2_eff = P2_MIN[6:0];
            else begin
                diff = P2_BASE[7:0] - grad;
                calc_p2_eff = (diff < P2_MIN[7:0]) ? P2_MIN[6:0] : diff[6:0];
            end
        end
    endfunction

    // 组合读取上行缓存并算出当前 4 条新路径向量
    wire [DMAX*PW-1:0] ul_prev_r = (x_eff > 0)         ? ul_prev_hold : {DMAX*PW{1'b0}};
    wire [DMAX*PW-1:0] u_prev_r  = u_row[x_eff];
    wire [DMAX*PW-1:0] ur_prev_r = (x_eff < IMG_W - 1) ? ur_row[x_eff + 1] : {DMAX*PW{1'b0}};

    wire [7:0] ul_luma_r = (x_eff > 0)         ? ul_luma_hold : 8'd0;
    wire [7:0] u_luma_r  = prev_row_luma[x_eff];
    wire [7:0] ur_luma_r = (x_eff < IMG_W - 1) ? prev_row_luma[x_eff + 1] : 8'd0;

    wire [6:0] p2_l  = calc_p2_eff(in_luma, prev_pix_luma);
    wire [6:0] p2_ul = calc_p2_eff(in_luma, ul_luma_r);
    wire [6:0] p2_u  = calc_p2_eff(in_luma, u_luma_r);
    wire [6:0] p2_ur = calc_p2_eff(in_luma, ur_luma_r);

    wire [DMAX*PW-1:0] cur_l_w  = (x_eff == 0)                   ? cost_to_path(in_cost_vec) : sgm_step_vec(in_cost_vec, l_prev_vec, p2_l);
    wire [DMAX*PW-1:0] cur_ul_w = (y_eff == 0 || x_eff == 0)     ? cost_to_path(in_cost_vec) : sgm_step_vec(in_cost_vec, ul_prev_r,  p2_ul);
    wire [DMAX*PW-1:0] cur_u_w  = (y_eff == 0)                   ? cost_to_path(in_cost_vec) : sgm_step_vec(in_cost_vec, u_prev_r,   p2_u);
    wire [DMAX*PW-1:0] cur_ur_w = (y_eff == 0 || x_eff == IMG_W-1)? cost_to_path(in_cost_vec) : sgm_step_vec(in_cost_vec, ur_prev_r,  p2_ur);

    integer d_i;
    reg [9:0] sum4;
    always @(posedge clk) begin
        if (!rst_n) begin
            cur_x         <= 12'd0;
            cur_y         <= 12'd0;
            prev_pix_luma <= 8'd0;
            ul_luma_hold  <= 8'd0;
            l_prev_vec    <= {DMAX*PW{1'b0}};
            ul_prev_hold  <= {DMAX*PW{1'b0}};
            out_valid     <= 1'b0;
            out_sof       <= 1'b0;
            out_eol       <= 1'b0;
            out_s_vec     <= {DMAX*10{1'b0}};
        end else if (in_valid) begin
            // 在原地更新 [x_eff] 之前，将本列旧值 (x_eff, y-1) 锁入 hold 寄存器供下一列 (x_eff+1) 的 45° UL 使用
            ul_luma_hold         <= prev_row_luma[x_eff];
            ul_prev_hold         <= ul_row[x_eff];
            prev_pix_luma        <= in_luma;
            l_prev_vec           <= cur_l_w;
            prev_row_luma[x_eff] <= in_luma;
            ul_row[x_eff]        <= cur_ul_w;
            u_row[x_eff]         <= cur_u_w;
            ur_row[x_eff]        <= cur_ur_w;

            out_valid <= 1'b1;
            out_sof   <= in_sof;
            out_eol   <= in_eol;
            for (d_i = 0; d_i < DMAX; d_i = d_i + 1) begin
                sum4 = {3'd0, cur_l_w[d_i*PW +: PW]}  +
                       {3'd0, cur_ul_w[d_i*PW +: PW]} +
                       {3'd0, cur_u_w[d_i*PW +: PW]}  +
                       {3'd0, cur_ur_w[d_i*PW +: PW]};
                out_s_vec[d_i*10 +: 10] <= sum4;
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
