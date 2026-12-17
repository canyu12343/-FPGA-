//=============================================================================
// dvp_down4_capture.v -- DVP RGB565 -> Luma -> 4x4 Box-Averaged 160x120 Capture
// Runs in camera pclk domain, writes tear-free snapshot to dual-clock BRAM.
// 100% synchronous RAMs (ZERO LUTM / ZERO Adm-4096).
//=============================================================================
module dvp_down4_capture (
    input  wire        pclk,
    input  wire        rst_async,     // active-high reset from clk domain
    input  wire        vsync,
    input  wire        href,
    input  wire [7:0]  din,
    // Snapshot handshake from core clk domain (toggle-based CDC)
    input  wire        cap_req_tog,
    output reg         cap_done_tog,
    output reg         vsync_tog,
    output reg  [15:0] frame_cnt,
    // Core clk domain BRAM read port (read ONLY while idle after cap_done_tog)
    input  wire        rd_clk,
    input  wire [14:0] rd_addr,
    output wire [7:0]  rd_dout
);
    // Sync reset into pclk domain
    reg [1:0] rst_s;
    always @(posedge pclk or posedge rst_async) begin
        if (rst_async) rst_s <= 2'b11;
        else           rst_s <= {rst_s[0], 1'b0};
    end
    wire prst = rst_s[1];

    // Sync cap_req_tog into pclk domain
    reg [2:0] req_s;
    always @(posedge pclk) begin
        if (prst) req_s <= 3'b000;
        else      req_s <= {req_s[1:0], cap_req_tog};
    end
    wire req_tog_sync = req_s[2];

    // RGB565 -> Luma (identical to verified 01_code/vsrc/dvp_rx.v)
    reg        half;
    reg  [7:0] byte0;
    wire [7:0] r8    = {byte0[7:3], byte0[7:5]};
    wire [7:0] g8    = {byte0[2:0], din[7:5], byte0[2:1]};
    wire [7:0] b8    = {din[4:0],   din[4:2]};
    wire [9:0] y_sum = {2'b00, r8} + {1'b0, g8, 1'b0} + {2'b00, b8};
    wire [7:0] luma  = y_sum[9:2];

    reg        vs_d;
    reg        href_d;
    reg        active;
    reg        capturing;
    reg        req_ack;
    reg [9:0]  x;
    reg [9:0]  y;
    reg [14:0] y_base;
    reg [9:0]  h_acc;

    // 160 x 12-bit synchronous line accumulator (read on half==0, write on half==1 & x[1:0]==3)
    (* syn_ramstyle = "block_ram" *) reg [11:0] row_acc [0:159];
    reg  [11:0] row_acc_rd;
    reg         ra_we;
    reg  [7:0]  ra_waddr;
    reg  [11:0] ra_wdata;
    wire [7:0]  ra_raddr = (x[9:2] < 8'd160) ? x[9:2] : 8'd0;

    always @(posedge pclk) begin
        if (ra_we)
            row_acc[ra_waddr] <= ra_wdata;
        row_acc_rd <= row_acc[ra_raddr];
    end

    // Dual-clock 19,200 x 8-bit framebuffer BRAM
    reg         fb_we;
    reg  [14:0] fb_waddr;
    reg  [7:0]  fb_wdata;

    sdp_bram_19200x8 u_fb (
        .wr_clk  (pclk),
        .wr_en   (fb_we),
        .wr_addr (fb_waddr),
        .wr_din  (fb_wdata),
        .rd_clk  (rd_clk),
        .rd_addr (rd_addr),
        .rd_dout (rd_dout)
    );

    wire [9:0]  h_sum4 = h_acc + {2'b00, luma};
    wire [11:0] box16  = row_acc_rd + {2'b00, h_sum4};

    always @(posedge pclk) begin
        if (prst) begin
            vs_d         <= 1'b1;
            href_d       <= 1'b0;
            active       <= 1'b0;
            capturing    <= 1'b0;
            req_ack      <= 1'b0;
            cap_done_tog <= 1'b0;
            vsync_tog    <= 1'b0;
            frame_cnt    <= 16'd0;
            half         <= 1'b0;
            byte0        <= 8'd0;
            x            <= 10'd0;
            y            <= 10'd0;
            y_base       <= 15'd0;
            h_acc        <= 10'd0;
            ra_we        <= 1'b0;
            ra_waddr     <= 8'd0;
            ra_wdata     <= 12'd0;
            fb_we        <= 1'b0;
            fb_waddr     <= 15'd0;
            fb_wdata     <= 8'd0;
        end else begin
            vs_d  <= vsync;
            href_d<= href;
            ra_we <= 1'b0;
            fb_we <= 1'b0;

            if (vsync && !vs_d) begin
                vsync_tog <= ~vsync_tog;
                if (active)
                    frame_cnt <= frame_cnt + 16'd1;

                if (capturing) begin
                    capturing    <= 1'b0;
                    cap_done_tog <= ~cap_done_tog;
                end else if (req_tog_sync != req_ack) begin
                    capturing <= 1'b1;
                    req_ack   <= req_tog_sync;
                end

                active <= 1'b1;
                half   <= 1'b0;
                x      <= 10'd0;
                y      <= 10'd0;
                y_base <= 15'd0;
                h_acc  <= 10'd0;
            end else if (active) begin
                if (href) begin
                    if (!half) begin
                        byte0 <= din;
                        half  <= 1'b1;
                    end else begin
                        half <= 1'b0;
                        if (x < 10'd640 && y < 10'd480) begin
                            if (x[1:0] == 2'd0) begin
                                h_acc <= {2'b00, luma};
                            end else if (x[1:0] != 2'd3) begin
                                h_acc <= h_acc + {2'b00, luma};
                            end else begin
                                // 4th horizontal pixel of block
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
                        x <= x + 10'd1;
                    end
                end else begin
                    half <= 1'b0;
                    if (href_d && x != 10'd0) begin
                        if (y[1:0] == 2'd3 && y < 10'd480)
                            y_base <= y_base + 15'd160;
                        y <= y + 10'd1;
                    end
                    x <= 10'd0;
                end
            end
        end
    end
endmodule
