// =============================================================================
// udp_packet_framer.v — 成员 A: 契约 3 千兆网 UDP 双向成帧器与在线 LUT 热更新解析器
//
// 契约 3 帧布局 (Little-Endian):
//   [0..1] MAGIC=0x55AA (AA,55) | [2] MSG_TYPE | [3] FRAME_ID | [4..5] ROW_ID
//   [6..7] PAYLOAD_LEN | [8..8+LEN-1] PAYLOAD | [8+LEN..9+LEN] CRC16-CCITT
//
// TX 路径: 锁定元信息 (tx_start, msg_type, frame_id, row_id, plen) + 字节流载荷 -> 自动封包头并附 CRC16
// RX 路径: 解析上位机 UDP 包 (rx_valid/sop/eop/byte)，校验 MAGIC 与 CRC16；
//          当收到 0x10 LUT 块时生成写 DDR3/LUT 脉冲 (lut_wr_en/addr/data) 并请求发回 0x90 ACK。
// =============================================================================
module udp_packet_framer #(
    parameter STRICT_LUT_V9 = 0,
    parameter [7:0] LUT_EPOCH_V9 = 8'd0
)(
    input  wire        clk,
    input  wire        rst_n,

    // TX 请求接口 (每拍接收 1 个 payload 字节, 全流式封包)
    input  wire        tx_start,       // 脉冲: 启动新 UDP 包头输出
    input  wire [7:0]  tx_msg_type,
    input  wire [7:0]  tx_frame_id,
    input  wire [15:0] tx_row_id,
    input  wire [15:0] tx_payload_len,
    output wire        tx_pay_req,     // 高电平时请求外部给出 tx_pay_byte
    input  wire [7:0]  tx_pay_byte,

    output reg         udp_tx_valid,
    output reg         udp_tx_sop,
    output reg         udp_tx_eop,
    output reg  [7:0]  udp_tx_byte,
    output wire        tx_busy,

    // RX 解析接口 (来自 RGMII UDP MAC 接收端)
    input  wire        udp_rx_valid,
    input  wire        udp_rx_sop,
    input  wire        udp_rx_eop,
    input  wire [7:0]  udp_rx_byte,

    output reg         rx_pkt_ok,
    output reg         rx_pkt_err,
    output reg  [7:0]  rx_msg_type,
    output reg  [7:0]  rx_frame_id,
    output reg  [15:0] rx_row_id,

    // 0x10 LUT 热更新写出 + 0x90 ACK 触发
    output reg         lut_wr_en,
    output reg  [23:0] lut_wr_addr,
    output reg  [7:0]  lut_wr_data,
    output reg         lut_ack_req
);
    // -------------------------------------------------------------------------
    // TX 成帧状态机
    // -------------------------------------------------------------------------
    localparam TX_IDLE = 2'd0;
    localparam TX_HDR  = 2'd1;
    localparam TX_PAY  = 2'd2;
    localparam TX_CRC  = 2'd3;

    reg [1:0]  tx_st;
    reg [2:0]  tx_hdr_idx;
    reg [15:0] tx_pay_rem;
    reg [7:0]  r_mtype, r_fid;
    reg [15:0] r_rowid, r_plen;
    reg        tx_crc_idx;
    reg [15:0] tx_crc_latched;

    reg        tx_crc_clr, tx_crc_en;
    reg [7:0]  tx_crc_din;
    wire [15:0] tx_crc_val, tx_crc_next;

    crc16_ccitt u_tx_crc (
        .clk(clk), .rst_n(rst_n),
        .clr(tx_crc_clr), .valid(tx_crc_en), .data_byte(tx_crc_din),
        .crc_out(tx_crc_val), .crc_next(tx_crc_next)
    );

    assign tx_busy    = (tx_st != TX_IDLE);
    assign tx_pay_req = (tx_st == TX_PAY);

    reg [7:0] hdr_byte;
    always @(*) begin
        case (tx_hdr_idx)
            3'd0: hdr_byte = 8'hAA;
            3'd1: hdr_byte = 8'h55;
            3'd2: hdr_byte = r_mtype;
            3'd3: hdr_byte = r_fid;
            3'd4: hdr_byte = r_rowid[7:0];
            3'd5: hdr_byte = r_rowid[15:8];
            3'd6: hdr_byte = r_plen[7:0];
            3'd7: hdr_byte = r_plen[15:8];
            default: hdr_byte = 8'h00;
        endcase
    end

    always @(*) begin
        tx_crc_clr = 1'b0;
        tx_crc_en  = 1'b0;
        tx_crc_din = 8'd0;
        if (tx_st == TX_HDR) begin
            tx_crc_clr = (tx_hdr_idx == 3'd0);
            tx_crc_en  = 1'b1;
            tx_crc_din = hdr_byte;
        end else if (tx_st == TX_PAY) begin
            tx_crc_en  = 1'b1;
            tx_crc_din = tx_pay_byte;
        end
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            tx_st <= TX_IDLE; tx_hdr_idx <= 3'd0; tx_pay_rem <= 16'd0;
            r_mtype <= 8'd0; r_fid <= 8'd0; r_rowid <= 16'd0; r_plen <= 16'd0;
            tx_crc_idx <= 1'b0; tx_crc_latched <= 16'd0;
            udp_tx_valid <= 1'b0; udp_tx_sop <= 1'b0; udp_tx_eop <= 1'b0; udp_tx_byte <= 8'd0;
        end else begin
            udp_tx_valid <= 1'b0;
            udp_tx_sop   <= 1'b0;
            udp_tx_eop   <= 1'b0;

            case (tx_st)
                TX_IDLE: begin
                    if (tx_start) begin
                        r_mtype    <= tx_msg_type;
                        r_fid      <= tx_frame_id;
                        r_rowid    <= tx_row_id;
                        r_plen     <= tx_payload_len;
                        tx_hdr_idx <= 3'd0;
                        tx_st      <= TX_HDR;
                    end
                end

                TX_HDR: begin
                    udp_tx_valid <= 1'b1;
                    udp_tx_sop   <= (tx_hdr_idx == 3'd0);
                    udp_tx_byte  <= hdr_byte;
                    if (tx_hdr_idx == 3'd7) begin
                        if (r_plen == 16'd0) begin
                            tx_crc_latched <= tx_crc_next;
                            tx_crc_idx     <= 1'b0;
                            tx_st          <= TX_CRC;
                        end else begin
                            tx_pay_rem <= r_plen;
                            tx_st      <= TX_PAY;
                        end
                    end else begin
                        tx_hdr_idx <= tx_hdr_idx + 3'd1;
                    end
                end

                TX_PAY: begin
                    udp_tx_valid <= 1'b1;
                    udp_tx_byte  <= tx_pay_byte;
                    if (tx_pay_rem == 16'd1) begin
                        tx_crc_latched <= tx_crc_next;
                        tx_crc_idx     <= 1'b0;
                        tx_st          <= TX_CRC;
                    end else begin
                        tx_pay_rem <= tx_pay_rem - 16'd1;
                    end
                end

                TX_CRC: begin
                    udp_tx_valid <= 1'b1;
                    if (!tx_crc_idx) begin
                        udp_tx_byte <= tx_crc_latched[7:0];
                        tx_crc_idx  <= 1'b1;
                    end else begin
                        udp_tx_byte <= tx_crc_latched[15:8];
                        udp_tx_eop  <= 1'b1;
                        tx_st       <= TX_IDLE;
                    end
                end
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // RX 解析与 0x10 LUT 安全热更新状态机 (先缓存整包 -> 验完 CRC16 再原子提交!)
    // -------------------------------------------------------------------------
    reg [15:0] rx_idx;
    reg [15:0] rx_magic_r, rx_plen_r, rx_crc_rx_r, rx_crc_body_r;
    reg        rx_in_pkt;
    reg        rx_crc_clr, rx_crc_en;
    wire [15:0] rx_crc_val, rx_crc_next;

    // 同步 1R1W 整包暂存 BRAM (1536B, 彻底杜绝错 CRC 包污染活动 LUT!)
    (* syn_ramstyle = "block_ram" *) reg [7:0] rx_lut_buf [0:1535];
    reg        lut_com_act, lut_com_rd_v;
    reg [10:0] lut_com_idx, lut_com_len, lut_com_rd_idx;
    reg [23:0] lut_com_base;
    reg [7:0]  lut_com_rdata;
    reg        lut_com_last;

    // 仅对包头+载荷做 CRC 计算 (idx < 8 + rx_plen_r)
    wire rx_is_hdr   = rx_idx < 16'd8;
    wire rx_is_pay   = !rx_is_hdr && (rx_idx < (16'd8 + rx_plen_r));
    wire rx_is_crc0  = !rx_is_hdr && (rx_idx == (16'd8 + rx_plen_r));
    wire rx_is_crc1  = !rx_is_hdr && (rx_idx == (16'd9 + rx_plen_r));

    always @(*) begin
        rx_crc_clr = udp_rx_valid && udp_rx_sop;
        rx_crc_en  = udp_rx_valid && (udp_rx_sop || rx_is_hdr || rx_is_pay);
    end

    crc16_ccitt u_rx_crc (
        .clk(clk), .rst_n(rst_n),
        .clr(rx_crc_clr), .valid(rx_crc_en), .data_byte(udp_rx_byte),
        .crc_out(rx_crc_val), .crc_next(rx_crc_next)
    );

    wire [15:0] pay_off = rx_idx - 16'd8;
    // Strict grid mode is stop-and-wait. Preserve the metadata and RAM of
    // an accepted chunk until its final byte has left the read pipeline.
    wire lut_stream_busy = lut_com_act || lut_com_rd_v || lut_wr_en;
    wire bad_lut_header = (STRICT_LUT_V9 != 0) && (rx_msg_type == 8'h10)
        && (rx_frame_id != LUT_EPOCH_V9 || (|rx_row_id[15:14])
            || rx_plen_r == 0 || rx_plen_r > 16'd1024);


    always @(posedge clk) begin
        if (!rst_n) begin
            rx_idx <= 16'd0; rx_magic_r <= 16'd0; rx_plen_r <= 16'd0;
            rx_crc_rx_r <= 16'd0; rx_crc_body_r <= 16'd0; rx_in_pkt <= 1'b0;
            rx_pkt_ok <= 1'b0; rx_pkt_err <= 1'b0;
            rx_msg_type <= 8'd0; rx_frame_id <= 8'd0; rx_row_id <= 16'd0;
            lut_wr_en <= 1'b0; lut_wr_addr <= 24'd0; lut_wr_data <= 8'd0; lut_ack_req <= 1'b0;
            lut_com_act <= 1'b0; lut_com_rd_v <= 1'b0;
            lut_com_idx <= 11'd0; lut_com_len <= 11'd0; lut_com_rd_idx <= 11'd0;
            lut_com_base <= 24'd0; lut_com_rdata <= 8'd0; lut_com_last <= 1'b0;
        end else begin
            rx_pkt_ok   <= 1'b0;
            rx_pkt_err  <= 1'b0;
            lut_wr_en   <= 1'b0;
            lut_ack_req <= 1'b0;

            // 阶段 B: CRC 校验通过后的同步 BRAM 读出提交 (1 byte/clk)
            lut_com_rd_v <= 1'b0;
            if (lut_com_act) begin
                lut_com_rdata  <= rx_lut_buf[lut_com_idx];
                lut_com_rd_idx <= lut_com_idx;
                lut_com_rd_v   <= 1'b1;
                lut_com_last   <= (lut_com_idx + 11'd1 >= lut_com_len);
                if (lut_com_idx + 11'd1 >= lut_com_len) begin
                    lut_com_act <= 1'b0;
                end else begin
                    lut_com_idx <= lut_com_idx + 11'd1;
                end
            end
            if (lut_com_rd_v) begin
                lut_wr_en   <= 1'b1;
                lut_wr_addr <= lut_com_base + {13'd0, lut_com_rd_idx};
                lut_wr_data <= lut_com_rdata;
                if (lut_com_last)
                    lut_ack_req <= 1'b1;
            end

            // 阶段 A: 接收字节流并暂存 0x10 载荷 (绝不提前触发 lut_wr_en!)
            if (udp_rx_valid) begin
                if (udp_rx_sop && (STRICT_LUT_V9 != 0) && (lut_stream_busy || udp_rx_eop)) begin
                    rx_in_pkt <= 1'b0;
                    rx_pkt_err <= 1'b1;
                end else if (udp_rx_sop) begin
                    if ((STRICT_LUT_V9 != 0) && rx_in_pkt) rx_pkt_err <= 1'b1;
                    rx_in_pkt        <= 1'b1;
                    rx_magic_r[7:0]  <= udp_rx_byte;
                    rx_idx           <= 16'd1;
                end else if (rx_in_pkt) begin
                    case (rx_idx)
                        16'd1: rx_magic_r[15:8] <= udp_rx_byte;
                        16'd2: rx_msg_type      <= udp_rx_byte;
                        16'd3: rx_frame_id      <= udp_rx_byte;
                        16'd4: rx_row_id[7:0]   <= udp_rx_byte;
                        16'd5: rx_row_id[15:8]  <= udp_rx_byte;
                        16'd6: rx_plen_r[7:0]   <= udp_rx_byte;
                        16'd7: begin
                            rx_plen_r[15:8] <= udp_rx_byte;
                            if (udp_rx_byte == 8'd0 && rx_plen_r[7:0] == 8'd0)
                                rx_crc_body_r <= rx_crc_next;
                        end
                        default: begin
                            if (rx_is_pay) begin
                                if (rx_msg_type == 8'h10 && rx_magic_r == 16'h55AA && pay_off < 16'd1536) begin
                                    rx_lut_buf[pay_off[10:0]] <= udp_rx_byte;
                                end
                                if (rx_idx == (16'd7 + rx_plen_r))
                                    rx_crc_body_r <= rx_crc_next;
                            end else if (rx_is_crc0) begin
                                rx_crc_rx_r[7:0] <= udp_rx_byte;
                            end else if (rx_is_crc1) begin
                                rx_crc_rx_r[15:8] <= udp_rx_byte;
                            end
                        end
                    endcase

                    if (udp_rx_eop) begin
                        rx_in_pkt <= 1'b0;
                        if (!bad_lut_header && rx_magic_r == 16'h55AA && rx_is_crc1 &&
                            ({udp_rx_byte, rx_crc_rx_r[7:0]} == rx_crc_body_r)) begin
                            rx_pkt_ok <= 1'b1;
                            if (rx_msg_type == 8'h10) begin
                                if (rx_plen_r == 16'd0) begin
                                    lut_ack_req <= 1'b1;
                                end else if (rx_plen_r <= 16'd1536) begin
                                    lut_com_act  <= 1'b1;
                                    lut_com_idx  <= 11'd0;
                                    lut_com_len  <= rx_plen_r[10:0];
                                    lut_com_base <= {rx_row_id[13:0], 10'd0};
                                end
                            end
                        end else begin
                            rx_pkt_err <= 1'b1;
                        end
                    end
                    rx_idx <= rx_idx + 16'd1;
                end
            end
        end
    end
endmodule
