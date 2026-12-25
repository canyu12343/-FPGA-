// =============================================================================
// dvp_async_v6.v — OmniStereo-PG200 v6 Stage-B 真实双目 PCLK 域采集 + 异步 Gray-FIFO 跨时钟桥
//
// 职责:
//   - 在独立 cam_pclk 域解析 OV5640 RGB565 两字节 -> 8-bit 灰度 Y8 (Y ≈ (R*77 + G*150 + B*29)>>8)
//   - 输出 VSYNC 上升沿翻转 toggle (供 pair_timestamp_v6 公共时钟打标与 1 对 1 配对)
//   - 2-clock 同步 BRAM + Gray-code 指针异步 FIFO (DEPTH=2048x10b = {sof, eol, y8})
//     将 cam_pclk 域像素流无亚稳态跨入 100/105 MHz 核心处理时钟域!
// =============================================================================
module dvp_async_v6 #(
    parameter FIFO_AW = 11    // 2048 entries (~1.6 lines @ 720p, 1 DRM36K!)
)(
    // Camera PCLK domain
    input  wire        pclk,
    input  wire        pclk_rst_n,
    input  wire        cam_vsync,
    input  wire        cam_href,
    input  wire [7:0]  cam_data,
    output reg         vsync_tog_pclk,
    output reg         fifo_ovf_pclk,

    // Core processing clock domain
    input  wire        sys_clk,
    input  wire        sys_rst_n,
    input  wire        out_ready,
    output reg         out_valid,
    output reg         out_sof,
    output reg         out_eol,
    output reg  [7:0]  out_y8
);
    localparam integer DEPTH = (1 << FIFO_AW);

    // ---- Camera PCLK domain: RGB565 2-byte -> Y8 + SOF/EOL generation ----
    reg       vs_d, hr_d, byte_hi, sof_pend;
    reg [7:0] hi_byte;
    reg       wr_en;
    reg [9:0] wr_word; // {sof, eol, y8}

    wire [7:0] r8 = {hi_byte[7:3], hi_byte[7:5]};
    wire [7:0] g8 = {hi_byte[2:0], cam_data[7:5], hi_byte[2:1]};
    wire [7:0] b8 = {cam_data[4:0], cam_data[4:2]};
    wire [15:0] y_acc = r8 * 8'd77 + g8 * 8'd150 + b8 * 8'd29;

    // Async Gray-code FIFO pointers
    (* syn_ramstyle = "block_ram" *) reg [9:0] mem [0:DEPTH-1];
    reg [FIFO_AW:0] wr_bin, wr_gray, rd_gray_s1, rd_gray_s2;
    reg [FIFO_AW:0] rd_bin, rd_gray, wr_gray_s1, wr_gray_s2;

    function [FIFO_AW:0] bin2gray;
        input [FIFO_AW:0] b;
        begin
            bin2gray = b ^ (b >> 1);
        end
    endfunction

    wire [FIFO_AW:0] wr_bin_nxt  = wr_bin + {{FIFO_AW{1'b0}}, 1'b1};
    wire [FIFO_AW:0] wr_gray_nxt = bin2gray(wr_bin_nxt);
    wire fifo_full_pclk = (wr_gray_nxt == {~rd_gray_s2[FIFO_AW:FIFO_AW-1], rd_gray_s2[FIFO_AW-2:0]});

    always @(posedge pclk or negedge pclk_rst_n) begin
        if (!pclk_rst_n) begin
            vs_d <= 1'b0; hr_d <= 1'b0; byte_hi <= 1'b0; sof_pend <= 1'b0;
            hi_byte <= 8'd0; vsync_tog_pclk <= 1'b0; fifo_ovf_pclk <= 1'b0;
            wr_en <= 1'b0; wr_word <= 10'd0;
            wr_bin <= 0; wr_gray <= 0; rd_gray_s1 <= 0; rd_gray_s2 <= 0;
        end else begin
            rd_gray_s1 <= rd_gray;
            rd_gray_s2 <= rd_gray_s1;
            vs_d       <= cam_vsync;
            hr_d       <= cam_href;
            wr_en      <= 1'b0;

            if (cam_vsync && !vs_d) begin
                vsync_tog_pclk <= ~vsync_tog_pclk;
                sof_pend       <= 1'b1;
                byte_hi        <= 1'b0;
            end

            if (cam_href) begin
                if (!byte_hi) begin
                    hi_byte <= cam_data;
                    byte_hi <= 1'b1;
                end else begin
                    byte_hi  <= 1'b0;
                    wr_en    <= 1'b1;
                    wr_word  <= {sof_pend, 1'b0, y_acc[15:8]};
                    sof_pend <= 1'b0;
                end
            end else begin
                byte_hi <= 1'b0;
            end

            if (wr_en) begin
                if (!fifo_full_pclk) begin
                    // wr_en trails the low byte by one PCLK. HREF on this
                    // edge tells us whether another pixel follows.
                    mem[wr_bin[FIFO_AW-1:0]] <= {wr_word[9],!cam_href,wr_word[7:0]};
                    wr_bin  <= wr_bin_nxt;
                    wr_gray <= wr_gray_nxt;
                end else begin
                    fifo_ovf_pclk <= 1'b1;
                end
            end
        end
    end

    // ---- Core sys_clk domain: sync FIFO read ----
    wire fifo_empty_sys = (rd_gray == wr_gray_s2);
    wire can_load = !out_valid || out_ready;
    wire do_rd = !fifo_empty_sys && can_load;
    wire [FIFO_AW:0] rd_bin_nxt  = rd_bin + {{FIFO_AW{1'b0}}, 1'b1};
    wire [FIFO_AW:0] rd_gray_nxt = bin2gray(rd_bin_nxt);


    always @(posedge sys_clk) begin
        if (!sys_rst_n) begin
            wr_gray_s1 <= 0; wr_gray_s2 <= 0;
            rd_bin <= 0; rd_gray <= 0;

            out_valid <= 1'b0; out_sof <= 1'b0; out_eol <= 1'b0; out_y8 <= 8'd0;
        end else begin
            wr_gray_s1 <= wr_gray;
            wr_gray_s2 <= wr_gray_s1;
            if (can_load) out_valid <= do_rd;
            if (do_rd) begin
                {out_sof,out_eol,out_y8} <= mem[rd_bin[FIFO_AW-1:0]];
                rd_bin    <= rd_bin_nxt;
                rd_gray   <= rd_gray_nxt;
            end
        end
    end
endmodule
