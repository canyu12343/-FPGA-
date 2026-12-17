// =============================================================================
// dvp_down4_fb_v61.v — Parameterizable Dual-Clock DVP RGB565 -> Luma -> 4x4 Box-Avg Capture BRAM
//
// Completes the missing write-path in dual_uart_v6.v (P3 offline board RTL closure):
//   - Runs in camera pclk domain, decodes RGB565 (2 bytes/px, HREF-synced phase) -> Y8 = (R+2G+B)>>2.
//   - DOWN_FACTOR = 4 (real 640x480 -> 160x120) or 1 (fast 1:1 raw simulation mode).
//   - 100% synchronous dual-clock BRAM (row_acc + fb_ram), zero LUTM / zero Adm-4096.
//   - Toggle-CDC handshake (cap_req_tog -> cap_done_tog) commits atomically ONLY after complete
//     full-height frame capture; flags cap_err_tog on short/truncated frame!
// =============================================================================
module dvp_down4_fb_v61 #(
    parameter integer OUT_W       = 160,
    parameter integer OUT_H       = 120,
    parameter integer DOWN_FACTOR = 4     // 4: 640x480->160x120; 1: direct OUT_W x OUT_H
)(
    input  wire        pclk,
    input  wire        rst_async,
    input  wire        vsync,
    input  wire        href,
    input  wire [7:0]  din,

    // Toggle CDC handshake with core clock domain
    input  wire        cap_req_tog,
    output reg         cap_done_tog,
    output reg         cap_err_flag,
    output reg         vsync_tog,
    output reg  [15:0] frame_cnt,

    // Core clock domain synchronous BRAM read port (mutually exclusive with active capture!)
    input  wire        rd_clk,
    input  wire [14:0] rd_addr,
    output reg  [7:0]  rd_dout
);
    localparam integer IN_W    = OUT_W * DOWN_FACTOR;
    localparam integer IN_H    = OUT_H * DOWN_FACTOR;
    localparam integer FB_SIZE = OUT_W * OUT_H;

    // Reset synchronizer in pclk domain
    reg [1:0] rst_s;
    always @(posedge pclk or posedge rst_async) begin
        if (rst_async) rst_s <= 2'b11;
        else           rst_s <= {rst_s[0], 1'b0};
    end
    wire prst = rst_s[1];

    // Synchronize cap_req_tog into pclk domain
    reg [2:0] req_s;
    always @(posedge pclk) begin
        if (prst) req_s <= 3'b000;
        else      req_s <= {req_s[1:0], cap_req_tog};
    end
    wire req_tog_sync = req_s[2];

    // RGB565 -> 8-bit Luma (identical to verified 01_code/vsrc/dvp_rx.v)
    reg        half;
    reg  [7:0] byte0;
    wire [7:0] r8    = {byte0[7:3], byte0[7:5]};
    wire [7:0] g8    = {byte0[2:0], din[7:5], byte0[2:1]};
    wire [7:0] b8    = {din[4:0],   din[4:2]};
    wire [9:0] y_sum = {2'b00, r8} + {1'b0, g8, 1'b0} + {2'b00, b8};
    wire [7:0] luma  = y_sum[9:2];

    reg        vs_d, href_d, active, capturing, req_ack;
    reg [10:0] x, y;
    reg [14:0] y_base;
    reg [9:0]  h_acc;
    reg [14:0] wr_rows_ok;

    // 4x4 row accumulator BRAM (only used when DOWN_FACTOR == 4)
    (* syn_ramstyle = "block_ram" *) reg [11:0] row_acc [0:OUT_W-1];
    reg [11:0] row_acc_rd;
    reg        ra_we;
    reg [7:0]  ra_waddr;
    reg [11:0] ra_wdata;
    wire [7:0] ra_raddr = (x[10:2] < OUT_W[8:0]) ? x[9:2] : 8'd0;

    always @(posedge pclk) begin
        if (ra_we) row_acc[ra_waddr] <= ra_wdata;
        row_acc_rd <= row_acc[ra_raddr];
    end

    // True dual-clock synchronous framebuffer BRAM
    (* syn_ramstyle = "block_ram" *) reg [7:0] fb_ram [0:FB_SIZE-1];
    reg        fb_we;
    reg [14:0] fb_waddr;
    reg [7:0]  fb_wdata;

    always @(posedge pclk) begin
        if (fb_we && fb_waddr < FB_SIZE[14:0])
            fb_ram[fb_waddr] <= fb_wdata;
    end
    always @(posedge rd_clk) begin
        rd_dout <= fb_ram[rd_addr];
    end

    wire [9:0]  h_sum4 = h_acc + {2'b00, luma};
    wire [11:0] box16  = row_acc_rd + {2'b00, h_sum4};

    always @(posedge pclk) begin
        if (prst) begin
            vs_d <= 1'b1; href_d <= 1'b0; active <= 1'b0; capturing <= 1'b0; req_ack <= 1'b0;
            cap_done_tog <= 1'b0; cap_err_flag <= 1'b0; vsync_tog <= 1'b0; frame_cnt <= 16'd0;
            half <= 1'b0; byte0 <= 8'd0; x <= 11'd0; y <= 11'd0; y_base <= 15'd0; h_acc <= 10'd0;
            wr_rows_ok <= 15'd0;
            ra_we <= 1'b0; ra_waddr <= 8'd0; ra_wdata <= 12'd0;
            fb_we <= 1'b0; fb_waddr <= 15'd0; fb_wdata <= 8'd0;
        end else begin
            vs_d  <= vsync;
            href_d <= href;
            ra_we <= 1'b0;
            fb_we <= 1'b0;

            if (vsync && !vs_d) begin
                vsync_tog <= ~vsync_tog;
                if (active) frame_cnt <= frame_cnt + 16'd1;

                if (capturing) begin
                    capturing    <= 1'b0;
                    cap_err_flag <= (wr_rows_ok != OUT_H[14:0]);
                    cap_done_tog <= ~cap_done_tog;
                end else if (req_tog_sync != req_ack) begin
                    capturing    <= 1'b1;
                    req_ack      <= req_tog_sync;
                    cap_err_flag <= 1'b0;
                end

                active     <= 1'b1;
                half       <= 1'b0;
                x          <= 11'd0;
                y          <= 11'd0;
                y_base     <= 15'd0;
                h_acc      <= 10'd0;
                wr_rows_ok <= 15'd0;
            end else if (active) begin
                if (href) begin
                    if (!half) begin
                        byte0 <= din;
                        half  <= 1'b1;
                    end else begin
                        half <= 1'b0;
                        if (x < IN_W[10:0] && y < IN_H[10:0]) begin
                            if (DOWN_FACTOR == 1) begin
                                if (capturing) begin
                                    fb_we    <= 1'b1;
                                    fb_waddr <= y_base + {4'd0, x};
                                    fb_wdata <= luma;
                                end
                            end else begin
                                if (x[1:0] == 2'd0) begin
                                    h_acc <= {2'b00, luma};
                                end else if (x[1:0] != 2'd3) begin
                                    h_acc <= h_acc + {2'b00, luma};
                                end else begin
                                    if (y[1:0] == 2'd0) begin
                                        ra_we    <= 1'b1;
                                        ra_waddr <= x[9:2];
                                        ra_wdata <= {2'b00, h_sum4};
                                    end else if (y[1:0] != 2'd3) begin
                                        ra_we    <= 1'b1;
                                        ra_waddr <= x[9:2];
                                        ra_wdata <= box16;
                                    end else if (capturing) begin
                                        fb_we    <= 1'b1;
                                        fb_waddr <= y_base + {7'd0, x[9:2]};
                                        fb_wdata <= box16[11:4];
                                    end
                                end
                            end
                        end
                        x <= x + 11'd1;
                    end
                end else begin
                    half <= 1'b0;
                    if (href_d && x != 11'd0) begin
                        if (DOWN_FACTOR == 1) begin
                            if (y < IN_H[10:0] && x == IN_W[10:0]) begin
                                y_base     <= y_base + OUT_W[14:0];
                                wr_rows_ok <= wr_rows_ok + 15'd1;
                            end
                        end else begin
                            if (y[1:0] == 2'd3 && y < IN_H[10:0] && x == IN_W[10:0]) begin
                                y_base     <= y_base + OUT_W[14:0];
                                wr_rows_ok <= wr_rows_ok + 15'd1;
                            end
                        end
                        y <= y + 11'd1;
                    end
                    x <= 11'd0;
                end
            end
        end
    end
endmodule
