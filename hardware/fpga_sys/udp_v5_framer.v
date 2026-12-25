// =============================================================================
// udp_v5_framer.v — OmniStereo-PG200 v5 千兆网行切片协议成帧器 (P2.2)
//
// 精确对齐 v5 22B 小端应用头 + <=1280B 载荷 + 2B CRC-16/CCITT (覆盖头+载荷):
//   [0..1]   magic16  = 16'h5655 ("UV")
//   [2]      ver8     = 8'd5
//   [3]      type8    = 0x01=LeftY8, 0x02=RightY8, 0x03=DispQ6, 0x04=Meta/Calib, 0x10=LUT
//   [4..7]   frame32  = frame_id[31:0] (LE)
//   [8..9]   epoch16  = cfg_epoch[15:0] (LE)
//   [10..11] row16    = row_id[15:0] (LE)
//   [12..13] offset16 = byte_offset_in_row[15:0] (LE)
//   [14..15] len16    = payload_len[15:0] (LE, <= 1280)
//   [16..17] width16  = img_width[15:0] (LE)
//   [18..19] height16 = img_height[15:0] (LE)
//   [20]     frac8    = FRAC (4 or 6)
//   [21]     flags8   = {is_fused, flip_hw, ae_locked, right_present, 4'd0}
//   [22..22+len-1]    = payload bytes
//   [22+len..23+len]  = CRC-16/CCITT (LE, poly 0x1021, init 0xFFFF)
// =============================================================================
module udp_v5_framer #(
    parameter [15:0] MAX_SLICE_BYTES = 16'd1280
)(
    input  wire        clk,
    input  wire        rst_n,

    input  wire        tx_start,
    input  wire [7:0]  tx_type,
    input  wire [31:0] tx_frame_id,
    input  wire [15:0] tx_cfg_epoch,
    input  wire [15:0] tx_row_id,
    input  wire [15:0] tx_offset,
    input  wire [15:0] tx_len,
    input  wire [15:0] tx_width,
    input  wire [15:0] tx_height,
    input  wire [7:0]  tx_frac,
    input  wire [7:0]  tx_flags,

    output wire        tx_pay_req,
    input  wire [7:0]  tx_pay_byte,

    output reg         udp_tx_valid,
    output reg         udp_tx_sop,
    output reg         udp_tx_eop,
    output reg  [7:0]  udp_tx_byte,
    output wire        tx_busy
);
    localparam [1:0]
        S_IDLE = 2'd0,
        S_HDR  = 2'd1,
        S_PAY  = 2'd2,
        S_CRC  = 2'd3;

    reg [1:0]  st;
    reg [4:0]  hdr_idx;
    reg [15:0] pay_rem;
    reg        crc_hi_phase;

    reg [7:0]  lat_type, lat_frac, lat_flags;
    reg [31:0] lat_fid;
    reg [15:0] lat_ep, lat_row, lat_off, lat_len, lat_w, lat_h;
    reg [15:0] crc_reg;

    assign tx_busy    = (st != S_IDLE);
    assign tx_pay_req = (st == S_PAY);

    function [15:0] crc16_step;
        input [15:0] c_in;
        input [7:0]  d;
        integer i;
        reg [15:0] c;
        begin
            c = c_in ^ {d, 8'h00};
            for (i = 0; i < 8; i = i + 1) begin
                if (c[15]) c = {c[14:0], 1'b0} ^ 16'h1021;
                else       c = {c[14:0], 1'b0};
            end
            crc16_step = c;
        end
    endfunction

    reg [7:0] hdr_byte;
    always @(*) begin
        case (hdr_idx)
            5'd0:  hdr_byte = 8'h55;
            5'd1:  hdr_byte = 8'h56;
            5'd2:  hdr_byte = 8'd5;
            5'd3:  hdr_byte = lat_type;
            5'd4:  hdr_byte = lat_fid[7:0];
            5'd5:  hdr_byte = lat_fid[15:8];
            5'd6:  hdr_byte = lat_fid[23:16];
            5'd7:  hdr_byte = lat_fid[31:24];
            5'd8:  hdr_byte = lat_ep[7:0];
            5'd9:  hdr_byte = lat_ep[15:8];
            5'd10: hdr_byte = lat_row[7:0];
            5'd11: hdr_byte = lat_row[15:8];
            5'd12: hdr_byte = lat_off[7:0];
            5'd13: hdr_byte = lat_off[15:8];
            5'd14: hdr_byte = lat_len[7:0];
            5'd15: hdr_byte = lat_len[15:8];
            5'd16: hdr_byte = lat_w[7:0];
            5'd17: hdr_byte = lat_w[15:8];
            5'd18: hdr_byte = lat_h[7:0];
            5'd19: hdr_byte = lat_h[15:8];
            5'd20: hdr_byte = lat_frac;
            default: hdr_byte = lat_flags;
        endcase
    end

    wire [15:0] clamped_len = (tx_len > MAX_SLICE_BYTES) ? MAX_SLICE_BYTES : tx_len;

    always @(posedge clk) begin
        if (!rst_n) begin
            st <= S_IDLE; hdr_idx <= 5'd0; pay_rem <= 16'd0; crc_hi_phase <= 1'b0;
            lat_type <= 8'd0; lat_frac <= 8'd6; lat_flags <= 8'd0;
            lat_fid <= 32'd0; lat_ep <= 16'd0; lat_row <= 16'd0;
            lat_off <= 16'd0; lat_len <= 16'd0; lat_w <= 16'd0; lat_h <= 16'd0;
            crc_reg <= 16'hFFFF;
            udp_tx_valid <= 1'b0; udp_tx_sop <= 1'b0; udp_tx_eop <= 1'b0; udp_tx_byte <= 8'd0;
        end else begin
            udp_tx_valid <= 1'b0;
            udp_tx_sop   <= 1'b0;
            udp_tx_eop   <= 1'b0;

            case (st)
                S_IDLE: begin
                    if (tx_start) begin
                        lat_type     <= tx_type;
                        lat_fid      <= tx_frame_id;
                        lat_ep       <= tx_cfg_epoch;
                        lat_row      <= tx_row_id;
                        lat_off      <= tx_offset;
                        lat_len      <= clamped_len;
                        lat_w        <= tx_width;
                        lat_h        <= tx_height;
                        lat_frac     <= tx_frac;
                        lat_flags    <= tx_flags;
                        hdr_idx      <= 5'd0;
                        pay_rem      <= clamped_len;
                        crc_reg      <= 16'hFFFF;
                        crc_hi_phase <= 1'b0;
                        st           <= S_HDR;
                    end
                end

                S_HDR: begin
                    udp_tx_valid <= 1'b1;
                    udp_tx_sop   <= (hdr_idx == 5'd0);
                    udp_tx_byte  <= hdr_byte;
                    crc_reg      <= crc16_step(crc_reg, hdr_byte);
                    if (hdr_idx == 5'd21) begin
                        st <= (pay_rem != 16'd0) ? S_PAY : S_CRC;
                    end else begin
                        hdr_idx <= hdr_idx + 5'd1;
                    end
                end

                S_PAY: begin
                    udp_tx_valid <= 1'b1;
                    udp_tx_byte  <= tx_pay_byte;
                    crc_reg      <= crc16_step(crc_reg, tx_pay_byte);
                    if (pay_rem == 16'd1) begin
                        pay_rem <= 16'd0;
                        st      <= S_CRC;
                    end else begin
                        pay_rem <= pay_rem - 16'd1;
                    end
                end

                S_CRC: begin
                    udp_tx_valid <= 1'b1;
                    if (!crc_hi_phase) begin
                        udp_tx_byte  <= crc_reg[7:0];
                        crc_hi_phase <= 1'b1;
                    end else begin
                        udp_tx_byte  <= crc_reg[15:8];
                        udp_tx_eop   <= 1'b1;
                        crc_hi_phase <= 1'b0;
                        st           <= S_IDLE;
                    end
                end
            endcase
        end
    end
endmodule
