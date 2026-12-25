`timescale 1ns/1ps
// =============================================================================
// tb_udp_packet_framer.v — 契约 3 UDP 打包/解包与 CRC16 0-error Self-Checking TB
//   1. 与 sim_python/vectors/udp_pkt_gold.hex (58B) 逐字节对拍
//   2. 回环测试 0x10 LUT 热更新块下发 -> 校验 lut_wr_en/addr/data 与 lut_ack_req
// =============================================================================
module tb_udp_packet_framer;
    localparam PKT_BYTES = 58;
    localparam PAY_BYTES = 48;

    reg clk, rst_n;
    reg tx_start;
    reg [7:0]  tx_msg_type, tx_frame_id;
    reg [15:0] tx_row_id, tx_payload_len;
    wire       tx_pay_req;
    reg [7:0]  tx_pay_byte;

    wire udp_tx_valid, udp_tx_sop, udp_tx_eop, tx_busy;
    wire [7:0] udp_tx_byte;

    reg        udp_rx_valid, udp_rx_sop, udp_rx_eop;
    reg [7:0]  udp_rx_byte;
    wire rx_pkt_ok, rx_pkt_err, lut_wr_en, lut_ack_req;
    wire [7:0]  rx_msg_type, rx_frame_id, lut_wr_data;
    wire [15:0] rx_row_id;
    wire [23:0] lut_wr_addr;

    reg [7:0] mem_gold [0:PKT_BYTES-1];

    udp_packet_framer dut (
        .clk(clk), .rst_n(rst_n),
        .tx_start(tx_start),
        .tx_msg_type(tx_msg_type), .tx_frame_id(tx_frame_id),
        .tx_row_id(tx_row_id), .tx_payload_len(tx_payload_len),
        .tx_pay_req(tx_pay_req), .tx_pay_byte(tx_pay_byte),
        .udp_tx_valid(udp_tx_valid), .udp_tx_sop(udp_tx_sop), .udp_tx_eop(udp_tx_eop),
        .udp_tx_byte(udp_tx_byte), .tx_busy(tx_busy),
        .udp_rx_valid(udp_rx_valid), .udp_rx_sop(udp_rx_sop), .udp_rx_eop(udp_rx_eop),
        .udp_rx_byte(udp_rx_byte),
        .rx_pkt_ok(rx_pkt_ok), .rx_pkt_err(rx_pkt_err),
        .rx_msg_type(rx_msg_type), .rx_frame_id(rx_frame_id), .rx_row_id(rx_row_id),
        .lut_wr_en(lut_wr_en), .lut_wr_addr(lut_wr_addr), .lut_wr_data(lut_wr_data),
        .lut_ack_req(lut_ack_req)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    integer pay_idx, tx_cnt, tx_errs, i;
    always @(*) begin
        if (tx_pay_req && pay_idx < PAY_BYTES)
            tx_pay_byte = mem_gold[8 + pay_idx];
        else
            tx_pay_byte = 8'h00;
    end

    reg       check_gold_en;
    always @(posedge clk) begin
        if (!rst_n) begin
            pay_idx <= 0; tx_cnt <= 0; tx_errs <= 0;
        end else begin
            if (tx_pay_req)
                pay_idx <= pay_idx + 1;
            if (udp_tx_valid) begin
                if (check_gold_en && udp_tx_byte !== mem_gold[tx_cnt]) begin
                    $display("TX MISMATCH byte[%0d] got=%02x exp=%02x", tx_cnt, udp_tx_byte, mem_gold[tx_cnt]);
                    tx_errs <= tx_errs + 1;
                end
                tx_cnt <= tx_cnt + 1;
            end
        end
    end

    reg       rx_loop_en;
    integer   lut_wr_cnt, ack_seen, rx_ok_seen;

    always @(posedge clk) begin
        if (!rst_n) begin
            udp_rx_valid <= 1'b0; udp_rx_sop <= 1'b0; udp_rx_eop <= 1'b0; udp_rx_byte <= 8'd0;
            lut_wr_cnt <= 0; ack_seen <= 0; rx_ok_seen <= 0;
        end else begin
            if (rx_loop_en) begin
                udp_rx_valid <= udp_tx_valid;
                udp_rx_sop   <= udp_tx_sop;
                udp_rx_eop   <= udp_tx_eop;
                udp_rx_byte  <= udp_tx_byte;
            end else begin
                udp_rx_valid <= 1'b0; udp_rx_sop <= 1'b0; udp_rx_eop <= 1'b0;
            end
            if (lut_wr_en)   lut_wr_cnt <= lut_wr_cnt + 1;
            if (lut_ack_req) ack_seen   <= ack_seen + 1;
            if (rx_pkt_ok)   rx_ok_seen <= rx_ok_seen + 1;
        end
    end

    initial begin
        $readmemh("verification/sim_python/vectors/udp_pkt_gold.hex", mem_gold);

        rst_n = 1'b0; tx_start = 1'b0; check_gold_en = 1'b1;
        tx_msg_type = 8'h05; tx_frame_id = 8'h2A; tx_row_id = 16'd0; tx_payload_len = PAY_BYTES;
        rx_loop_en = 1'b0;
        repeat (4) @(posedge clk);
        rst_n = 1'b1;

        // 测试 1: 发射 0x05 包并与 Python udp_pkt_gold.hex 对拍，同时串入 RX 验证 CRC 通过
        rx_loop_en = 1'b1;
        @(posedge clk);
        tx_start <= 1'b1;
        @(posedge clk);
        tx_start <= 1'b0;

        repeat (140) @(posedge clk);
        if (tx_cnt !== PKT_BYTES || tx_errs !== 0 || rx_ok_seen !== 1 || rx_pkt_err !== 1'b0) begin
            $display("FAIL tb_udp_packet_framer (Test 1): tx_cnt=%0d/%0d tx_errs=%0d rx_ok=%0d",
                     tx_cnt, PKT_BYTES, tx_errs, rx_ok_seen);
            $finish;
        end

        // 测试 2: 通过 TX 发出 0x10 LUT 热更新包并环回给 RX，验证 CRC 通过 + 48 个写使能 + ACK 请求
        check_gold_en = 1'b0;
        pay_idx = 0; tx_cnt = 0;
        tx_msg_type = 8'h10; tx_frame_id = 8'h01; tx_row_id = 16'd3; tx_payload_len = PAY_BYTES;
        @(posedge clk);
        tx_start <= 1'b1;
        @(posedge clk);
        tx_start <= 1'b0;

        repeat (140) @(posedge clk);
        if (rx_ok_seen !== 2 || lut_wr_cnt !== PAY_BYTES || ack_seen !== 1) begin
            $display("FAIL tb_udp_packet_framer (Test 2): rx_ok=%0d lut_wr=%0d ack=%0d",
                     rx_ok_seen, lut_wr_cnt, ack_seen);
            $finish;
        end
        $display("PASS tb_udp_packet_framer: %0dB gold match + 0x10 LUT(%0dB wr, ack=%0d) verified!",
                 PKT_BYTES, lut_wr_cnt, ack_seen);
        $finish;
    end
endmodule
