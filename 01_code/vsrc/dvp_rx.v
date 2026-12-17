//=============================================================================
// dvp_rx.v -- one DVP camera receiver (pclk domain)
//-----------------------------------------------------------------------------
//  OV5640 DVP timing, same convention as the vendor dual camera demo:
//    - VSYNC rising edge starts a new frame (the pulse sits in the vertical
//      blanking, the active lines follow with VSYNC low)
//    - HREF high marks a valid line, one pixel byte per PCLK rising edge
//  The block only counts and measures; the pixel stream itself is forwarded by
//  the frame grabber that will be added together with the DDR3 frame buffer.
//
//  Outputs are the statistics of the LAST COMPLETED frame plus a frame toggle
//  that the system clock domain uses as a "new frame" handshake.  The shadow
//  registers are stable for a whole frame period, which makes the multi-bit
//  crossing to clk_sys safe (toggle synchroniser + quasi static data bus).
//=============================================================================
module dvp_rx (
    input  wire        pclk,
    input  wire        rst,          // pclk domain reset, async assert / sync release
    input  wire        vsync,
    input  wire        href,
    input  wire [7:0]  din,          // pixel byte, only counted in this revision
    // statistics of the last completed frame
    output reg  [31:0] frame_cnt,
    output reg  [15:0] sh_lines,
    output reg  [31:0] sh_pixels,
    output reg         frame_tog,    // toggles once per completed frame
    // live status
    output reg         active,       // inside a frame
    output wire [15:0] live_lines,   // lines seen in the current frame
    // pixel stream for the frame grabber (same pixel clock domain)
    output wire        pix_we,       // one pclk pulse per valid byte
    output wire [7:0]  pix_data
);
    reg        vs_d, href_d;
    reg [15:0] line_cnt;
    reg [31:0] pix_cnt;

    // RGB565 over 8 bit DVP: two bytes per pixel ({R5,G3}, {G3,B5} or {B5,G3}, {G3,R5}).
    // Extract R/G/B fields and compute true luma (R + 2*G + B) / 4 so the low bits
    // of Green sitting at din[7:5] never wrap into bit 7 MSB noise.
    reg        half;             // 0: expecting the first byte
    reg  [7:0] byte0;
    wire [7:0] r8 = {byte0[7:3], byte0[7:5]};
    wire [7:0] g8 = {byte0[2:0], din[7:5], byte0[2:1]};
    wire [7:0] b8 = {din[4:0],   din[4:2]};
    wire [9:0] y_sum = {2'b00, r8} + {1'b0, g8, 1'b0} + {2'b00, b8};
    wire [7:0] luma = y_sum[9:2];

    assign live_lines = line_cnt;
    assign pix_we      = href && active && half;
    assign pix_data    = luma;

    always @(posedge pclk) begin
        if (rst) begin
            vs_d      <= 1'b1;
            href_d    <= 1'b0;
            line_cnt  <= 16'd0;
            pix_cnt   <= 32'd0;
            frame_cnt <= 32'd0;
            sh_lines  <= 16'd0;
            sh_pixels <= 32'd0;
            frame_tog <= 1'b0;
            active    <= 1'b0;
            half      <= 1'b0;
            byte0     <= 8'd0;
        end else begin
            vs_d   <= vsync;
            href_d <= href;

            // byte -> pixel decimation (two bytes per pixel)
            if (href && active) begin
                if (!half) begin
                    byte0 <= din;
                    half  <= 1'b1;
                end else begin
                    half  <= 1'b0;
                end
            end else begin
                half <= 1'b0;
            end

            // ---- frame boundary: VSYNC rising edge -------------------
            if (vsync && !vs_d) begin
                if (active) begin
                    sh_lines  <= line_cnt;
                    sh_pixels <= pix_cnt;
                    frame_cnt <= frame_cnt + 32'd1;
                    frame_tog <= ~frame_tog;
                end
                line_cnt <= 16'd0;
                pix_cnt  <= 32'd0;
                active   <= 1'b1;
            end else begin
                // ---- line counting: HREF rising edge ------------------
                if (href && !href_d && active)
                    line_cnt <= line_cnt + 16'd1;
                // ---- pixel counting: one per finished pixel ---------
                if (href && active && half)
                    pix_cnt <= pix_cnt + 32'd1;
            end
        end
    end

endmodule
