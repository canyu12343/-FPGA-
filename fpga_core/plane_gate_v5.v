// =============================================================================
// plane_gate_v5.v — OmniStereo-PG200 v5 硬件视差域桌面平面扣除与前景门控 (P1.6)
//
// 数学规格:
//   q_plane(x, y) = a*x + b*y + c
//   - 系数 a, b, c 为 signed 32-bit, 格式为 Q6 视差码再带 16 位小数 (即 2^16 缩放)
//   - 零逐像素乘法器: 使用 s48 行起点累加器 row_acc 与列累加器 col_acc
//   - SOF 双银行原子切换: 运行中写入 cfg_shadow_*, 在下一个 in_sof 同拍原子生效!
//   - 输出有符号残差 out_res_q6 = q - round(q_plane >> 16)、前景有效位 out_fg_valid、
//     透传 8-bit 置信度与帧描述符 (out_frame_id, out_cfg_epoch)!
// =============================================================================
module plane_gate_v5 #(
    parameter IMG_W = 1280,
    parameter IMG_H = 720
)(
    input  wire               clk,
    input  wire               rst_n,

    // Shadow bank config write (committed atomically on next SOF!)
    input  wire               cfg_wr_en,
    input  wire               cfg_plane_en,
    input  wire signed [31:0] cfg_a_q22,     // Q6 + 16 frac bits
    input  wire signed [31:0] cfg_b_q22,
    input  wire signed [31:0] cfg_c_q22,
    input  wire signed [15:0] cfg_margin_q6, // foreground residual threshold (Q6)
    input  wire [15:0]        cfg_d_min_q6,  // fallback range when plane_en=0
    input  wire [15:0]        cfg_d_max_q6,
    input  wire [15:0]        cfg_epoch_in,

    // Input pixel stream
    input  wire               in_valid,
    input  wire               in_sof,
    input  wire               in_eol,
    input  wire [31:0]        in_frame_id,
    input  wire [15:0]        in_disp_q6,
    input  wire [7:0]         in_luma,
    input  wire [7:0]         in_conf,

    // Output stream (2-stage registered pipeline)
    output reg                out_valid,
    output reg                out_sof,
    output reg                out_eol,
    output reg  [31:0]        out_frame_id,
    output reg  [15:0]        out_cfg_epoch,
    output reg  [15:0]        out_disp_q6,
    output reg  [7:0]         out_luma,
    output reg  signed [15:0] out_res_q6,
    output reg                out_fg_valid,
    output reg  [7:0]         out_conf,
    output reg  [19:0]        out_fg_cnt
);
    // Shadow bank
    reg               sh_en;
    reg signed [31:0] sh_a, sh_b, sh_c;
    reg signed [15:0] sh_margin;
    reg [15:0]        sh_dmin, sh_dmax, sh_epoch;

    // Active bank (atomically updated on in_sof)
    reg               act_en;
    reg signed [31:0] act_a, act_b, act_c;
    reg signed [15:0] act_margin;
    reg [15:0]        act_dmin, act_dmax, act_epoch;
    reg [31:0]        act_fid;

    // Effective active params on SOF cycle
    wire               eff_en     = in_sof ? sh_en     : act_en;
    wire signed [31:0] eff_a      = in_sof ? sh_a      : act_a;
    wire signed [31:0] eff_b      = in_sof ? sh_b      : act_b;
    wire signed [31:0] eff_c      = in_sof ? sh_c      : act_c;
    wire signed [15:0] eff_margin = in_sof ? sh_margin : act_margin;
    wire [15:0]        eff_dmin   = in_sof ? sh_dmin   : act_dmin;
    wire [15:0]        eff_dmax   = in_sof ? sh_dmax   : act_dmax;
    wire [15:0]        eff_epoch  = in_sof ? sh_epoch  : act_epoch;
    wire [31:0]        eff_fid    = in_sof ? in_frame_id : act_fid;

    reg [11:0] cur_x, cur_y;
    wire [11:0] x_eff = in_sof ? 12'd0 : cur_x;
    wire [11:0] y_eff = in_sof ? 12'd0 : cur_y;

    reg signed [47:0] row_acc, col_acc;
    wire signed [47:0] eff_c_48 = {{16{eff_c[31]}}, eff_c};
    wire signed [47:0] eff_a_48 = {{16{eff_a[31]}}, eff_a};
    wire signed [47:0] eff_b_48 = {{16{eff_b[31]}}, eff_b};

    wire signed [47:0] cur_qplane_48 = in_sof ? eff_c_48 :
                                       (x_eff == 12'd0) ? row_acc : col_acc;

    // Stage 1: Round q_plane >> 16 and latch stream
    reg               s1_v, s1_sof, s1_eol, s1_en;
    reg [31:0]        s1_fid;
    reg [15:0]        s1_epoch, s1_disp, s1_dmin, s1_dmax;
    reg signed [15:0] s1_margin;
    reg signed [31:0] s1_qplane;
    reg [7:0]         s1_luma, s1_conf;

    wire signed [47:0] qplane_rnd = cur_qplane_48 + 48'sd32768;

    always @(posedge clk) begin
        if (!rst_n) begin
            sh_en <= 1'b0; sh_a <= 32'sd0; sh_b <= 32'sd0; sh_c <= 32'sd0;
            sh_margin <= 16'sd0; sh_dmin <= 16'd64; sh_dmax <= 16'd6144; sh_epoch <= 16'd0;
            act_en <= 1'b0; act_a <= 32'sd0; act_b <= 32'sd0; act_c <= 32'sd0;
            act_margin <= 16'sd0; act_dmin <= 16'd64; act_dmax <= 16'd6144; act_epoch <= 16'd0; act_fid <= 32'd0;
            cur_x <= 12'd0; cur_y <= 12'd0;
            row_acc <= 48'sd0; col_acc <= 48'sd0;
            s1_v <= 1'b0; s1_sof <= 1'b0; s1_eol <= 1'b0; s1_en <= 1'b0;
            s1_fid <= 32'd0; s1_epoch <= 16'd0; s1_disp <= 16'hFFFF;
            s1_dmin <= 16'd0; s1_dmax <= 16'hFFFF; s1_margin <= 16'sd0;
            s1_qplane <= 32'sd0; s1_luma <= 8'd0; s1_conf <= 8'd0;
        end else begin
            if (cfg_wr_en) begin
                sh_en     <= cfg_plane_en;
                sh_a      <= cfg_a_q22;
                sh_b      <= cfg_b_q22;
                sh_c      <= cfg_c_q22;
                sh_margin <= cfg_margin_q6;
                sh_dmin   <= cfg_d_min_q6;
                sh_dmax   <= cfg_d_max_q6;
                sh_epoch  <= cfg_epoch_in;
            end

            s1_v <= in_valid;
            if (in_valid) begin
                if (in_sof) begin
                    act_en     <= sh_en;
                    act_a      <= sh_a;
                    act_b      <= sh_b;
                    act_c      <= sh_c;
                    act_margin <= sh_margin;
                    act_dmin   <= sh_dmin;
                    act_dmax   <= sh_dmax;
                    act_epoch  <= sh_epoch;
                    act_fid    <= in_frame_id;
                    // P0.3 FIX: row_acc holds current row base C; EOL advances row_acc to C+B!
                    row_acc    <= eff_c_48;
                    col_acc    <= eff_c_48 + eff_a_48;
                    cur_x      <= 12'd1;
                    cur_y      <= 12'd0;
                end else if (in_eol || x_eff == IMG_W - 1) begin
                    row_acc <= row_acc + eff_b_48;
                    col_acc <= row_acc + eff_b_48;
                    cur_x   <= 12'd0;
                    cur_y   <= (y_eff == IMG_H - 1) ? 12'd0 : (y_eff + 12'd1);
                end else begin
                    col_acc <= cur_qplane_48 + eff_a_48;
                    cur_x   <= x_eff + 12'd1;
                    cur_y   <= y_eff;
                end

                s1_sof    <= in_sof;
                s1_eol    <= in_eol;
                s1_en     <= eff_en;
                s1_fid    <= eff_fid;
                s1_epoch  <= eff_epoch;
                s1_disp   <= in_disp_q6;
                s1_dmin   <= eff_dmin;
                s1_dmax   <= eff_dmax;
                s1_margin <= eff_margin;
                s1_qplane <= qplane_rnd[47:16];
                s1_luma   <= in_luma;
                s1_conf   <= in_conf;
            end
        end
    end

    // Stage 2: Signed residual + foreground mask + frame foreground counter
    wire               disp_ok_w = (s1_disp != 16'hFFFF) && (s1_disp <= s1_dmax);
    wire signed [31:0] res_full  = $signed({16'd0, s1_disp}) - s1_qplane;
    wire signed [15:0] res_sat   = (res_full > 32'sd32767)  ? 16'sd32767 :
                                   (res_full < -32'sd32768) ? -16'sd32768 : res_full[15:0];
    wire               fg_w      = disp_ok_w && (s1_en ? (res_full >= $signed({{16{s1_margin[15]}}, s1_margin}))
                                                       : (s1_disp >= s1_dmin));

    always @(posedge clk) begin
        if (!rst_n) begin
            out_valid <= 1'b0; out_sof <= 1'b0; out_eol <= 1'b0;
            out_frame_id <= 32'd0; out_cfg_epoch <= 16'd0;
            out_disp_q6 <= 16'hFFFF; out_luma <= 8'd0; out_res_q6 <= 16'sd0;
            out_fg_valid <= 1'b0; out_conf <= 8'd0; out_fg_cnt <= 20'd0;
        end else begin
            out_valid <= s1_v;
            if (s1_v) begin
                out_sof       <= s1_sof;
                out_eol       <= s1_eol;
                out_frame_id  <= s1_fid;
                out_cfg_epoch <= s1_epoch;
                out_disp_q6   <= s1_disp;
                out_luma      <= s1_luma;
                out_res_q6    <= disp_ok_w ? res_sat : 16'sd0;
                out_fg_valid  <= fg_w;
                out_conf      <= s1_conf;
                if (s1_sof)
                    out_fg_cnt <= fg_w ? 20'd1 : 20'd0;
                else if (fg_w)
                    out_fg_cnt <= out_fg_cnt + 20'd1;
            end
        end
    end
endmodule
