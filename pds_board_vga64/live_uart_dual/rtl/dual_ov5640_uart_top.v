//=============================================================================
// dual_ov5640_uart_top.v -- Pango PG2L200H Real-Time Dual-OV5640 UART Streamer
//-----------------------------------------------------------------------------
// - Pure Verilog-2001, single 27 MHz core clock (ZERO PLL, ZERO DDR3, ZERO CPU)
// - Auto-initializes BOTH OV5640 cameras (640x480@30 RGB565, indoor AE boost)
// - Captures simultaneous 4x4 box-averaged 160x120 8-bit grayscale pairs
// - Streams CRC16-protected binary stereo frames @ 921600 8N2 (~2.2 FPS live!)
//   over on-board CP210x COM9 (uart_tx = C24).
//
// Packet Format (38,418 bytes):
//   [0..3]       : Magic 0xAA 0x55 0xD2 0x01
//   [4..5]       : frame_id[15:0] (LE)
//   [6..7]       : width = 160 (LE)
//   [8..9]       : height = 120 (LE)
//   [10]         : flags = {4'b0, cam2_to, cam1_to, cam2_ok, cam1_ok}
//   [11]         : skew_ms (0..255 ms between cam1/cam2 capture finish)
//   [12..13]     : cam1_frames[15:0] (LE)
//   [14..15]     : cam2_frames[15:0] (LE)
//   [16..19215]  : CAM1 160x120 8-bit grayscale
//   [19216..38415]: CAM2 160x120 8-bit grayscale
//   [38416..38417]: CRC-16/CCITT (poly 0x1021, init 0xFFFF, LE) over [0..38415]
//=============================================================================
module dual_ov5640_uart_top #(
    parameter integer CLK_FREQ    = 27000000,
    parameter integer UART_DIV    = 29,        // 931,034 baud 8N2 (+0.86% vs CP2102 921600)
    parameter integer POR_CYCLES  = 675000,
    parameter integer RST_CYCLES  = 270000,
    parameter integer WAIT_CYCLES = 2700000,
    parameter integer CAP_TIMEOUT = 8100000    // 300 ms @ 27 MHz
)(
    input  wire       clk,
    input  wire       rstn,
    input  wire       key,
    output wire       uart_tx,
    input  wire       uart_rx,
    output wire [7:0] led,
    inout  wire [2:0] i2c_scl,
    inout  wire [2:0] i2c_sda,
    input  wire       cam1_pclk,
    input  wire       cam1_href,
    input  wire       cam1_vsync,
    input  wire [7:0] cam1_data,
    output wire       cam1_reset,
    input  wire       cam2_pclk,
    input  wire       cam2_href,
    input  wire       cam2_vsync,
    input  wire [7:0] cam2_data,
    output wire       cam2_reset
);
    // Sync active-high reset in 27 MHz domain
    reg [2:0] rst_sync;
    always @(posedge clk or negedge rstn) begin
        if (!rstn) rst_sync <= 3'b111;
        else       rst_sync <= {rst_sync[1:0], 1'b0};
    end
    wire rst = rst_sync[2];

    // Camera hardware reset release (~19.4 ms low then high, same as 01_code)
    reg [19:0] cam_por;
    always @(posedge clk) begin
        if (rst)
            cam_por <= 20'd0;
        else if (!cam_por[19])
            cam_por <= cam_por + 20'd1;
    end
    assign cam1_reset = cam_por[19];
    assign cam2_reset = cam_por[19];

    // Dual OV5640 SCCB initializer v5 (HW 180-deg flip + fault-checked Master-Slave AE lock!)
    wire cam1_ok, cam2_ok, ae_locked, init_done;
    wire [3:0] init_err_flags;
    wire flip_hw_ok;
    ov5640_dual_init_sync #(.FRAME_SYNC(1),
        .CLK_FREQ    (CLK_FREQ),
        .POR_CYCLES  (POR_CYCLES),
        .RST_CYCLES  (RST_CYCLES),
        .AE_CYCLES   (WAIT_CYCLES)
    ) u_init (
        .clk       (clk),
        .rst       (rst || !cam_por[19]),
        .i2c_scl   (i2c_scl),
        .i2c_sda   (i2c_sda),
        .cam1_ok   (cam1_ok),
        .cam2_ok   (cam2_ok),
        .vsync1(cam1_vsync),.vsync2(cam2_vsync),.flip_verified(flip_hw_ok),
        .vts_valid(1'b0),.vts_eye(1'b0),.vts_value(16'd0),
        .ae_locked (ae_locked),
        .init_done (init_done),
        .err_flags (init_err_flags)
    );

    // Dual DVP 4x4 downsampling snapshotters
    reg         cap_req_tog;
    wire        cap1_done_tog, cap2_done_tog;
    wire        vs1_tog, vs2_tog;
    wire [15:0] cam1_frames, cam2_frames;
    reg  [14:0] fb_raddr;
    wire [7:0]  fb1_dout, fb2_dout;

    dvp_down4_capture u_cap1 (
        .pclk         (cam1_pclk),
        .rst_async    (rst),
        .vsync        (cam1_vsync),
        .href         (cam1_href),
        .din          (cam1_data),
        .cap_req_tog  (cap_req_tog),
        .cap_done_tog (cap1_done_tog),
        .vsync_tog    (vs1_tog),
        .frame_cnt    (cam1_frames),
        .rd_clk       (clk),
        .rd_addr      (fb_raddr),
        .rd_dout      (fb1_dout)
    );

    dvp_down4_capture u_cap2 (
        .pclk         (cam2_pclk),
        .rst_async    (rst),
        .vsync        (cam2_vsync),
        .href         (cam2_href),
        .din          (cam2_data),
        .cap_req_tog  (cap_req_tog),
        .cap_done_tog (cap2_done_tog),
        .vsync_tog    (vs2_tog),
        .frame_cnt    (cam2_frames),
        .rd_clk       (clk),
        .rd_addr      (fb_raddr),
        .rd_dout      (fb2_dout)
    );

    // Sync camera toggles into 27 MHz domain
    reg [2:0] c1_done_s, c2_done_s, vs1_s, vs2_s;
    always @(posedge clk) begin
        if (rst) begin
            c1_done_s <= 3'b000;
            c2_done_s <= 3'b000;
            vs1_s     <= 3'b000;
            vs2_s     <= 3'b000;
        end else begin
            c1_done_s <= {c1_done_s[1:0], cap1_done_tog};
            c2_done_s <= {c2_done_s[1:0], cap2_done_tog};
            vs1_s     <= {vs1_s[1:0], vs1_tog};
            vs2_s     <= {vs2_s[1:0], vs2_tog};
        end
    end
    wire c1_done_pulse = (c1_done_s[2] != c1_done_s[1]);
    wire c2_done_pulse = (c2_done_s[2] != c2_done_s[1]);

    // UART 8N2 transmitter
    reg        tx_start;
    reg  [7:0] tx_data;
    wire       tx_busy;
    uart_tx_8n2 #(
        .CLK_DIV(UART_DIV)
    ) u_uart (
        .clk      (clk),
        .rst      (rst),
        .tx_start (tx_start),
        .tx_data  (tx_data),
        .tx_busy  (tx_busy),
        .tx_pin   (uart_tx)
    );

    // CRC-16/CCITT byte update function (poly 0x1021)
    function [15:0] crc16_next;
        input [15:0] crc_in;
        input [7:0]  d;
        integer i;
        reg [15:0] c;
        begin
            c = crc_in ^ {d, 8'h00};
            for (i = 0; i < 8; i = i + 1) begin
                if (c[15]) c = {c[14:0], 1'b0} ^ 16'h1021;
                else       c = {c[14:0], 1'b0};
            end
            crc16_next = c;
        end
    endfunction

    // Main capture + stream FSM
    localparam [2:0]
        M_WAIT_INIT = 3'd0,
        M_ARM_CAP   = 3'd1,
        M_WAIT_CAP  = 3'd2,
        M_SEND_PREP = 3'd3,
        M_SEND_WAIT = 3'd4,
        M_SEND_FIRE = 3'd5,
        M_SEND_BUSY = 3'd6;

    reg [2:0]  mst;
    reg        c1_got, c2_got;
    reg        c1_to, c2_to;
    reg [23:0] cap_timer;
    reg [23:0] skew_cycles;
    reg [7:0]  skew_ms;
    reg [15:0] frame_id;
    reg [15:0] cam1_fr_lat, cam2_fr_lat;
    reg [15:0] byte_idx;    // 0 .. 38417
    reg [15:0] crc_reg;
    reg        tx_led_tog;

    // Select header/payload/CRC byte
    reg [7:0] cur_byte;
    always @* begin
        if (byte_idx < 16'd16) begin
            case (byte_idx[3:0])
                4'd0:  cur_byte = 8'hAA;
                4'd1:  cur_byte = 8'h55;
                4'd2:  cur_byte = 8'hD2;
                4'd3:  cur_byte = 8'h01;
                4'd4:  cur_byte = frame_id[7:0];
                4'd5:  cur_byte = frame_id[15:8];
                4'd6:  cur_byte = 8'd160;
                4'd7:  cur_byte = 8'd0;
                4'd8:  cur_byte = 8'd120;
                4'd9:  cur_byte = 8'd0;
                4'd10: cur_byte = {2'b00, flip_hw_ok, ae_locked, c2_to, c1_to, cam2_ok, cam1_ok}; // bit5=flip_hw, bit4=ae_locked
                4'd11: cur_byte = skew_ms;
                4'd12: cur_byte = cam1_fr_lat[7:0];
                4'd13: cur_byte = cam1_fr_lat[15:8];
                4'd14: cur_byte = cam2_fr_lat[7:0];
                4'd15: cur_byte = cam2_fr_lat[15:8];
                default: cur_byte = 8'h00;
            endcase
        end else if (byte_idx < 16'd19216) begin
            cur_byte = fb1_dout;
        end else if (byte_idx < 16'd38416) begin
            cur_byte = fb2_dout;
        end else if (byte_idx == 16'd38416) begin
            cur_byte = crc_reg[7:0];
        end else begin
            cur_byte = crc_reg[15:8];
        end
    end

    wire [15:0] raddr_c1 = byte_idx - 16'd16;
    wire [15:0] raddr_c2 = byte_idx - 16'd19216;

    // Approximate ms from 27MHz cycles: cycles >> 15 ~ 1.21 ms units (good diagnostic)
    wire [7:0] skew_ms_calc = (skew_cycles[23:15] > 9'd255) ? 8'd255 : skew_cycles[22:15];

    always @(posedge clk) begin
        if (rst) begin
            mst         <= M_WAIT_INIT;
            cap_req_tog <= 1'b0;
            c1_got      <= 1'b0;
            c2_got      <= 1'b0;
            c1_to       <= 1'b0;
            c2_to       <= 1'b0;
            cap_timer   <= 24'd0;
            skew_cycles <= 24'd0;
            skew_ms     <= 8'd0;
            frame_id    <= 16'd0;
            cam1_fr_lat <= 16'd0;
            cam2_fr_lat <= 16'd0;
            byte_idx    <= 16'd0;
            fb_raddr    <= 15'd0;
            crc_reg     <= 16'hFFFF;
            tx_start    <= 1'b0;
            tx_data     <= 8'd0;
            tx_led_tog  <= 1'b0;
        end else begin
            tx_start <= 1'b0;

            case (mst)
                M_WAIT_INIT: begin
                    if (init_done)
                        mst <= M_ARM_CAP;
                end

                M_ARM_CAP: begin
                    cap_req_tog <= ~cap_req_tog;
                    c1_got      <= 1'b0;
                    c2_got      <= 1'b0;
                    c1_to       <= 1'b0;
                    c2_to       <= 1'b0;
                    cap_timer   <= 24'd0;
                    skew_cycles <= 24'd0;
                    mst         <= M_WAIT_CAP;
                end

                M_WAIT_CAP: begin
                    if (c1_done_pulse) c1_got <= 1'b1;
                    if (c2_done_pulse) c2_got <= 1'b1;
                    if (c1_got ^ c2_got)
                        skew_cycles <= skew_cycles + 24'd1;

                    if ((c1_got || c1_done_pulse) && (c2_got || c2_done_pulse)) begin
                        skew_ms     <= skew_ms_calc;
                        cam1_fr_lat <= cam1_frames;
                        cam2_fr_lat <= cam2_frames;
                        byte_idx    <= 16'd0;
                        crc_reg     <= 16'hFFFF;
                        tx_led_tog  <= ~tx_led_tog;
                        mst         <= M_SEND_PREP;
                    end else if (cap_timer >= CAP_TIMEOUT) begin
                        c1_to       <= !c1_got;
                        c2_to       <= !c2_got;
                        skew_ms     <= 8'hFF;
                        cam1_fr_lat <= cam1_frames;
                        cam2_fr_lat <= cam2_frames;
                        byte_idx    <= 16'd0;
                        crc_reg     <= 16'hFFFF;
                        tx_led_tog  <= ~tx_led_tog;
                        mst         <= M_SEND_PREP;
                    end else begin
                        cap_timer <= cap_timer + 24'd1;
                    end
                end

                M_SEND_PREP: begin
                    // Drive BRAM read address 1 cycle before sampling (full 16-bit sub!)
                    if (byte_idx >= 16'd16 && byte_idx < 16'd19216)
                        fb_raddr <= raddr_c1[14:0];
                    else if (byte_idx >= 16'd19216 && byte_idx < 16'd38416)
                        fb_raddr <= raddr_c2[14:0];
                    else
                        fb_raddr <= 15'd0;
                    mst <= M_SEND_WAIT;
                end

                M_SEND_WAIT: begin
                    // 1-cycle BRAM output registered; wait if UART still busy
                    if (!tx_busy)
                        mst <= M_SEND_FIRE;
                end

                M_SEND_FIRE: begin
                    tx_data  <= cur_byte;
                    tx_start <= 1'b1;
                    if (byte_idx < 16'd38416)
                        crc_reg <= crc16_next(crc_reg, cur_byte);
                    mst <= M_SEND_BUSY;
                end

                M_SEND_BUSY: begin
                    // Wait 1 cycle so tx_busy asserts, then advance
                    if (byte_idx == 16'd38417) begin
                        frame_id <= frame_id + 16'd1;
                        mst      <= M_ARM_CAP;
                    end else begin
                        byte_idx <= byte_idx + 16'd1;
                        mst      <= M_SEND_PREP;
                    end
                end

                default: mst <= M_WAIT_INIT;
            endcase
        end
    end

    // 1 Hz system heartbeat + diagnostic LEDs
    reg [24:0] hb_cnt;
    always @(posedge clk) begin
        if (rst) hb_cnt <= 25'd0;
        else     hb_cnt <= hb_cnt + 25'd1;
    end

    assign led[0] = hb_cnt[24];
    assign led[1] = init_done;
    assign led[2] = cam1_ok;
    assign led[3] = cam2_ok;
    assign led[4] = vs1_s[2];
    assign led[5] = vs2_s[2];
    assign led[6] = tx_led_tog;
    assign led[7] = c1_to | c2_to;

    // Silence unused port warnings cleanly
    wire _unused_ok = &{1'b0, key, uart_rx};
endmodule
