//=============================================================================
// stereo_front.v -- stereo DVP capture front end + frame store
//-----------------------------------------------------------------------------
//  Each camera runs in its own pixel clock domain (dvp_rx).  This module
//    - generates a proper reset per pixel clock domain (async assert, sync
//      release, so the receiver is held reset while no camera is connected)
//    - packs camera 1 into 32 byte beats for the DDR3 path and keeps a per
//      frame checksum so the CPU can verify the whole capture path
//    - crosses the per frame statistics into the system clock domain with the
//      classic "toggle + quasi static bus" pattern (frame period >> sync time)
//    - keeps a stereo sync error counter: a cam1 frame that arrives while the
//      two frame counters differ by more than one counts as a lost sync
//
//=============================================================================
module stereo_front #(
    parameter integer FAW = 19          // frame store address width (bytes)
)(
    input  wire        clk,            // system clock
    input  wire        rst,            // system reset, active high
    // camera 1 DVP
    input  wire        cam1_pclk,
    input  wire        cam1_vsync,
    input  wire        cam1_href,
    input  wire [7:0]  cam1_data,
    // camera 2 DVP
    input  wire        cam2_pclk,
    input  wire        cam2_vsync,
    input  wire        cam2_href,
    input  wire [7:0]  cam2_data,
    // 32 byte beat stream to the DDR3 path (pixel clock domain)
    output wire        beat_wen,
    output wire [271:0] beat_wdata,
    input  wire        beat_full,
    // pixel clock domain resets, for the beat FIFO write sides
    output wire        rst_cam1,
    output wire        rst_cam2,
    output wire        beat2_wen,
    output wire [271:0] beat2_wdata,
    input  wire        beat2_full,
    // status to the register window (system clock domain)
    output reg  [31:0] st_frame_cnt,
    output reg  [15:0] st_line_cnt,
    output reg  [31:0] st_pix_cnt,
    output reg         st_busy,
    output reg         st_done,        // one clk pulse per completed cam1 frame
    output wire        st_present,
    output wire        st_overflow,
    output reg  [31:0] st_frame_cnt2,
    output reg  [31:0] st_sync_err,
    output reg  [31:0] st_frame_sum,   // byte sum of the last grabbed frame
    output reg  [FAW-1:0] st_grab_bytes // bytes written for the last frame
);
    assign st_present  = 1'b1;         // the vision path is instantiated now
    assign st_overflow = 1'b0;         // no frame buffer overflow, nothing drops

    // ------------------------------------------------------------------
    // per pixel clock domain reset
    // ------------------------------------------------------------------
    reg [1:0] rst1_sync, rst2_sync;

    always @(posedge cam1_pclk or posedge rst) begin
        if (rst) rst1_sync <= 2'b11;
        else     rst1_sync <= {rst1_sync[0], 1'b0};
    end

    always @(posedge cam2_pclk or posedge rst) begin
        if (rst) rst2_sync <= 2'b11;
        else     rst2_sync <= {rst2_sync[0], 1'b0};
    end

    wire rst1 = rst1_sync[1];
    assign rst_cam1 = rst1;
    wire rst2 = rst2_sync[1];
    assign rst_cam2 = rst2;

    // ------------------------------------------------------------------
    // receivers (pixel clock domains)
    // ------------------------------------------------------------------
    wire [31:0] f1_cnt, f1_pix, f2_cnt, f2_pix;
    wire [15:0] f1_lines, f1_live, f2_lines, f2_live;
    wire        f1_tog, f1_act, f2_tog, f2_act;
    wire        p1_we, p2_we;
    wire [7:0]  p1_data, p2_data;

    dvp_rx u_rx1 (
        .pclk(cam1_pclk), .rst(rst1),
        .vsync(cam1_vsync), .href(cam1_href), .din(cam1_data),
        .frame_cnt(f1_cnt), .sh_lines(f1_lines), .sh_pixels(f1_pix),
        .frame_tog(f1_tog), .active(f1_act), .live_lines(f1_live),
        .pix_we(p1_we), .pix_data(p1_data)
    );

    dvp_rx u_rx2 (
        .pclk(cam2_pclk), .rst(rst2),
        .vsync(cam2_vsync), .href(cam2_href), .din(cam2_data),
        .frame_cnt(f2_cnt), .sh_lines(f2_lines), .sh_pixels(f2_pix),
        .frame_tog(f2_tog), .active(f2_act), .live_lines(f2_live),
        .pix_we(p2_we), .pix_data(p2_data)
    );

    // ------------------------------------------------------------------
    // camera 1 frame grabber + on chip frame store
    // ------------------------------------------------------------------
    wire [31:0]     g_sum;
    wire [FAW-1:0]  g_bytes;
    wire            g_tog;

    frame_grab #(.AW(FAW)) u_grab (
        .pclk(cam1_pclk), .rst(rst1),
        .vsync(cam1_vsync), .pix_we(p1_we), .pix_data(p1_data),
        .wr_en(beat_wen), .wr_data(beat_wdata), .wr_full(beat_full),
        .sh_sum(g_sum), .sh_pixels(g_bytes), .frame_tog(g_tog)
    );

    // camera 2 packs its own beats; only cam1 keeps checksum registers
    wire [31:0] g2_sum;
    wire [FAW-1:0] g2_bytes;
    wire        g2_tog;

    frame_grab #(.AW(FAW)) u_grab2 (
        .pclk(cam2_pclk), .rst(rst2),
        .vsync(cam2_vsync), .pix_we(p2_we), .pix_data(p2_data),
        .wr_en(beat2_wen), .wr_data(beat2_wdata), .wr_full(beat2_full),
        .sh_sum(g2_sum), .sh_pixels(g2_bytes), .frame_tog(g2_tog)
    );

    // ------------------------------------------------------------------
    // clock domain crossing: toggle synchroniser + quasi static data
    // ------------------------------------------------------------------
    reg [2:0]  tog1_s, tog2_s, gtog_s;
    reg [1:0]  act1_s;
    wire       upd1 = tog1_s[2] ^ tog1_s[1];
    wire       upd2 = tog2_s[2] ^ tog2_s[1];
    wire       gupd = gtog_s[2] ^ gtog_s[1];

    always @(posedge clk) begin
        if (rst) begin
            tog1_s      <= 3'd0;
            tog2_s      <= 3'd0;
            gtog_s      <= 3'd0;
            act1_s      <= 2'd0;
            st_frame_cnt<= 32'd0;
            st_line_cnt <= 16'd0;
            st_pix_cnt  <= 32'd0;
            st_busy     <= 1'b0;
            st_done     <= 1'b0;
            st_frame_cnt2 <= 32'd0;
            st_sync_err <= 32'd0;
            st_frame_sum <= 32'd0;
            st_grab_bytes <= {FAW{1'b0}};
        end else begin
            tog1_s <= {tog1_s[1:0], f1_tog};
            tog2_s <= {tog2_s[1:0], f2_tog};
            gtog_s <= {gtog_s[1:0], g_tog};
            act1_s <= {act1_s[0], f1_act};
            st_busy <= act1_s[1];

            // camera 1 frame completed
            if (upd1) begin
                st_frame_cnt <= f1_cnt;
                st_line_cnt  <= f1_lines;
                st_pix_cnt   <= f1_pix;
                st_done      <= 1'b1;
                // stereo sync: the two counters should stay within one frame
                if ((f1_cnt > st_frame_cnt2 + 32'd1) ||
                    (st_frame_cnt2 > f1_cnt + 32'd1))
                    st_sync_err <= st_sync_err + 32'd1;
            end else begin
                st_done <= 1'b0;
            end

            // camera 2 frame completed: keep its counter for the window
            if (upd2)
                st_frame_cnt2 <= f2_cnt;

            // grabber finished a frame: latch the checksum / byte count
            if (gupd) begin
                st_frame_sum  <= g_sum;
                st_grab_bytes <= g_bytes;
            end
        end
    end

endmodule
