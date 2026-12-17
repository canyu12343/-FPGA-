// =============================================================================
// rect_join_v6.v — OmniStereo-PG200 v6 同源光栅像素配对 FIFO (P0.1)
//
// 根治 v5 stereo_vision_top.v 中 1 行 zr_delay_ram 严重错行/错像素缺陷:
//   - 写口: 仅在入口真正接受校正像素 (wr_valid) 时写入一次 {L8, R8, okL, okR} (18-bit)
//   - 读口: 按 SGM+中值输出 (post_valid) 的严格光栅顺序每像素弹出一次
//   - 100% 同步 1R1W BRAM (默认 16384x18b = 294,912 bit ≈ 8 DRM36K, 容纳 12.8 行 720p!)
//   - post 的 disp_q / conf / luma / sof / eol 与同步 BRAM 读出同拍打 1 拍严格对齐!
//   - 全链路完整性自检: 追踪 wr_idx / rd_idx / fifo_used / fifo_peak / near_full /
//     underflow / overflow / luma 同源失配 / SOF-EOL 对齐错误，任何异常置 frame_poison!
// =============================================================================
module rect_join_v6 #(
    parameter IMG_W        = 1280,
    parameter IMG_H        = 720,
    parameter FIFO_AW      = 14,     // 2^14 = 16384 entries (~12.8 lines @ 1280)
    parameter NEAR_FULL_MG = 64
)(
    input  wire        clk,
    input  wire        rst_n,
    input  wire        flush,        // watchdog / error flush

    // Write side: accepted rectified stereo stream (st_in_v)
    input  wire        wr_valid,
    input  wire        wr_sof,
    input  wire        wr_eol,
    input  wire [31:0] wr_frame_id,
    input  wire [15:0] wr_cfg_epoch,
    input  wire [7:0]  wr_left_y,
    input  wire [7:0]  wr_right_y,
    input  wire        wr_left_ok,
    input  wire        wr_right_ok,
    output wire        wr_near_full,

    // Read side: SGM+median output stream (post_v)
    input  wire        post_valid,
    input  wire        post_sof,
    input  wire        post_eol,
    input  wire [7:0]  post_luma,
    input  wire [15:0] post_disp_q,
    input  wire [7:0]  post_conf,

    // Aligned output stream (1 cycle after post_valid, strictly same (fid, x, y)!)
    output reg         out_valid,
    output reg         out_sof,
    output reg         out_eol,
    output reg  [11:0] out_x,
    output reg  [11:0] out_y,
    output reg  [31:0] out_frame_id,
    output reg  [15:0] out_cfg_epoch,
    output reg  [7:0]  out_left_y,
    output reg  [7:0]  out_right_y,
    output reg         out_left_ok,
    output reg         out_right_ok,
    output reg  [15:0] out_disp_q,
    output reg  [7:0]  out_conf,
    output reg         out_frame_poison,

    // Diagnostics
    output wire [FIFO_AW:0] stat_used,
    output reg  [FIFO_AW:0] stat_peak,
    output reg  [3:0]       stat_err_flags // [3]=luma_mis, [2]=eol_mis, [1]=uflow, [0]=oflow
);
    localparam integer FIFO_DEPTH = (1 << FIFO_AW);
    localparam [FIFO_AW:0] NF_LIMIT = FIFO_DEPTH - NEAR_FULL_MG;

    // 18-bit payload: {L8[17:10], R8[9:2], okL[1], okR[0]}
    // Add 2 tag bits {wr_sof, wr_eol} -> 20-bit word (still 20b <= 36b -> 16384x20 -> 9 DRM36K, or keep 18b!)
    // Keeping 18b fits exact 8 DRM36K (2048x18 per DRM36K x 8 = 16384x18!)
    (* syn_ramstyle = "block_ram" *) reg [17:0] fifo_ram [0:FIFO_DEPTH-1];

    reg [FIFO_AW:0] wr_ptr, rd_ptr;
    wire [FIFO_AW:0] used_w = wr_ptr - rd_ptr;
    wire fifo_full  = (used_w >= FIFO_DEPTH[FIFO_AW:0]);
    wire fifo_empty = (wr_ptr == rd_ptr);

    assign stat_used    = used_w;
    assign wr_near_full = (used_w >= NF_LIMIT);

    wire do_wr = wr_valid && !fifo_full;
    wire do_rd = post_valid && !fifo_empty;

    // 4-slot frame descriptor ring (tracks fid/epoch for frames in flight between st_in & post)
    reg [31:0] fid_ring [0:3];
    reg [15:0] ep_ring  [0:3];
    reg [1:0]  fr_wr_ptr, fr_rd_ptr;

    reg [17:0] ram_q;
    reg        d1_v, d1_sof, d1_eol, d1_uf, d1_poison;
    reg [7:0]  d1_pluma, d1_conf;
    reg [15:0] d1_disp, d1_ep;
    reg [31:0] d1_fid;
    reg [11:0] rd_x, rd_y, d1_x, d1_y;

    wire [11:0] rx_eff = (post_valid && post_sof) ? 12'd0 : rd_x;
    wire [11:0] ry_eff = (post_valid && post_sof) ? 12'd0 : rd_y;

    always @(posedge clk) begin
        if (do_wr)
            fifo_ram[wr_ptr[FIFO_AW-1:0]] <= {wr_left_y, wr_right_y, wr_left_ok, wr_right_ok};
        if (do_rd)
            ram_q <= fifo_ram[rd_ptr[FIFO_AW-1:0]];
    end

    wire [7:0] q_ly  = d1_uf ? 8'd0 : ram_q[17:10];
    wire [7:0] q_ry  = d1_uf ? 8'd0 : ram_q[9:2];
    wire       q_okl = d1_uf ? 1'b0 : ram_q[1];
    wire       q_okr = d1_uf ? 1'b0 : ram_q[0];
    wire       luma_mis_now = d1_v && !d1_uf && (q_ly != d1_pluma);
    wire       eol_mis_now  = d1_v && (d1_eol != (d1_x == IMG_W - 1));

    integer k;
    always @(posedge clk) begin
        if (!rst_n || flush) begin
            wr_ptr <= 0; rd_ptr <= 0;
            fr_wr_ptr <= 2'd0; fr_rd_ptr <= 2'd0;
            for (k = 0; k < 4; k = k + 1) begin
                fid_ring[k] <= 32'd0;
                ep_ring[k]  <= 16'd0;
            end
            rd_x <= 12'd0; rd_y <= 12'd0;
            d1_v <= 1'b0; d1_sof <= 1'b0; d1_eol <= 1'b0; d1_uf <= 1'b0; d1_poison <= 1'b0;
            d1_pluma <= 8'd0; d1_conf <= 8'd0; d1_disp <= 16'hFFFF;
            d1_fid <= 32'd0; d1_ep <= 16'd0; d1_x <= 12'd0; d1_y <= 12'd0;
            out_valid <= 1'b0; out_sof <= 1'b0; out_eol <= 1'b0;
            out_x <= 12'd0; out_y <= 12'd0;
            out_frame_id <= 32'd0; out_cfg_epoch <= 16'd0;
            out_left_y <= 8'd0; out_right_y <= 8'd0;
            out_left_ok <= 1'b0; out_right_ok <= 1'b0;
            out_disp_q <= 16'hFFFF; out_conf <= 8'd0; out_frame_poison <= 1'b0;
            stat_peak <= 0;
            stat_err_flags <= 4'd0;
        end else begin
            // Write pointer & frame ring push
            if (wr_valid) begin
                if (wr_sof) begin
                    fid_ring[fr_wr_ptr] <= wr_frame_id;
                    ep_ring[fr_wr_ptr]  <= wr_cfg_epoch;
                    fr_wr_ptr           <= fr_wr_ptr + 2'd1;
                end
                if (!fifo_full) begin
                    wr_ptr <= wr_ptr + 1'b1;
                end else begin
                    stat_err_flags[0] <= 1'b1;
                    d1_poison         <= 1'b1;
                end
            end

            // Read pointer & Stage 1 align
            d1_v <= post_valid;
            if (post_valid) begin
                d1_sof   <= post_sof;
                d1_eol   <= post_eol;
                d1_pluma <= post_luma;
                d1_disp  <= post_disp_q;
                d1_conf  <= post_conf;
                d1_x     <= rx_eff;
                d1_y     <= ry_eff;

                if (post_sof) begin
                    d1_fid    <= fid_ring[fr_rd_ptr];
                    d1_ep     <= ep_ring[fr_rd_ptr];
                    fr_rd_ptr <= fr_rd_ptr + 2'd1;
                    d1_poison <= 1'b0;
                end

                if (!fifo_empty) begin
                    rd_ptr <= rd_ptr + 1'b1;
                    d1_uf  <= 1'b0;
                end else begin
                    d1_uf             <= 1'b1;
                    d1_poison         <= 1'b1;
                    stat_err_flags[1] <= 1'b1;
                end

                if (rx_eff == IMG_W - 1) begin
                    rd_x <= 12'd0;
                    rd_y <= (ry_eff == IMG_H - 1) ? 12'd0 : (ry_eff + 12'd1);
                end else begin
                    rd_x <= rx_eff + 12'd1;
                    rd_y <= ry_eff;
                end
            end

            // Track peak FIFO occupancy
            if (used_w > stat_peak)
                stat_peak <= used_w;

            // Stage 2: Dedicated fabric output register (zero combinational BRAM exit!)
            out_valid <= d1_v;
            if (d1_v) begin
                out_sof       <= d1_sof;
                out_eol       <= d1_eol;
                out_x         <= d1_x;
                out_y         <= d1_y;
                out_frame_id  <= d1_fid;
                out_cfg_epoch <= d1_ep;
                out_left_y    <= q_ly;
                out_right_y   <= q_ry;
                out_left_ok   <= q_okl && !d1_poison && !luma_mis_now;
                out_right_ok  <= q_okr && !d1_poison && !luma_mis_now;
                out_disp_q    <= (d1_poison || d1_uf) ? 16'hFFFF : d1_disp;
                out_conf      <= (d1_poison || d1_uf) ? 8'd0     : d1_conf;
                out_frame_poison <= d1_poison || d1_uf || luma_mis_now || eol_mis_now;
                if (luma_mis_now) stat_err_flags[3] <= 1'b1;
                if (eol_mis_now)  stat_err_flags[2] <= 1'b1;
            end
        end
    end
endmodule
