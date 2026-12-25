// =============================================================================
// udp_ipg_pacer.v — 成员 A: 千兆网 1Gbps 零丢包令牌桶包间间隔整形器 (IPG Pacer)
//
// 目的: 1280x720@30fps (左图8b + 深度16b = 663.6 Mbps) 在 DDR3 突发读时瞬时速率会冲到 1Gbps
//       造成 PC 网卡环形队列微突发丢包。本模块在每个 UDP 包尾 (eop) 后强制插入可配置的
//       最小帧隙 (cfg_ipg_cycles, 默认 56 拍 @ 125MHz = 448ns)，确保零丢包稳态发流！
// =============================================================================
module udp_ipg_pacer #(
    parameter DEFAULT_IPG = 16'd56
)(
    input  wire        clk,
    input  wire        rst_n,

    input  wire [15:0] cfg_ipg_cycles,
    input  wire        in_tx_req,      // 上游请求发新包
    input  wire        in_udp_eop,     // 当前包发送完毕脉冲
    input  wire        in_tx_busy,

    output wire        out_tx_grant,   // 令牌允许发射脉冲 (送入 udp_packet_framer.tx_start)
    output wire        out_pacer_wait
);
    reg [15:0] ipg_cnt;
    wire [15:0] eff_ipg = (cfg_ipg_cycles == 16'd0) ? DEFAULT_IPG : cfg_ipg_cycles;

    assign out_pacer_wait = (ipg_cnt != 16'd0);
    // 修复 EOP 同拍 busy 已低导致的重复授权竞争: EOP 当拍严禁再次 grant!
    assign out_tx_grant   = in_tx_req && !in_tx_busy && !in_udp_eop && !out_pacer_wait;

    always @(posedge clk) begin
        if (!rst_n) begin
            ipg_cnt <= 16'd0;
        end else if (in_udp_eop) begin
            ipg_cnt <= eff_ipg;
        end else if (ipg_cnt != 16'd0) begin
            ipg_cnt <= ipg_cnt - 16'd1;
        end
    end
endmodule
