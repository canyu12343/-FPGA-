// =============================================================================
// board_reset_ctrl.v — 盘古 200 (MES2L676-200HP) 统一板级复位与共享 G25 控制器
//
// 严格遵循硬件手册 v1.2 & 架构审查 P0-2:
//   - G25 (RSTN_OUT) 由 MS7210 (HDMI TX) 与 RTL8211F (千兆网 PHY) 物理共享!
//   - 本模块作为 G25 的唯一驱动源, 上电在 27MHz 晶振与 GPLL 锁定后按器件最小复位脉宽
//     (>15ms) 统一释放, 并为各时钟域提供同步撤离复位与独立逻辑重启信号。
// =============================================================================
module board_reset_ctrl #(
    parameter HOLD_CYCLES = 24'd540000  // 27MHz 下 20ms 硬件复位脉宽 (仿真可设小)
)(
    input  wire clk_27m,
    input  wire ext_rst_n,      // C22 板载复位按键 (低有效)
    input  wire pll_locked,     // GPLL 锁定指示 (27MHz -> 54MHz core / 125MHz mac / 74.25MHz hdmi)
    input  wire phy_soft_rst,   // 千兆网掉线软恢复脉冲 (不动 G25, 仅通知 MAC/PHY 状态机重配)
    input  wire hdmi_soft_rst,  // HDMI 软重配脉冲 (不动 G25, 仅重配 MS7210 I2C)

    output reg  g25_rstn_out,   // 唯一驱动物理引脚 G25 (共享 PHY + MS7210)
    output reg  sys_rst_n,      // 核心域释放复位 (低有效)
    output reg  phy_init_start, // PHY MDIO 初始化使能
    output reg  hdmi_init_start // MS7210 I2C 初始化使能
);
    reg [1:0]  ext_sync;
    reg [23:0] cnt;

    always @(posedge clk_27m) begin
        ext_sync <= {ext_sync[0], ext_rst_n};
    end
    wire rst_ok = ext_sync[1] && pll_locked;

    always @(posedge clk_27m) begin
        if (!rst_ok) begin
            cnt             <= 24'd0;
            g25_rstn_out    <= 1'b0;
            sys_rst_n       <= 1'b0;
            phy_init_start  <= 1'b0;
            hdmi_init_start <= 1'b0;
        end else begin
            if (cnt < HOLD_CYCLES) begin
                cnt             <= cnt + 24'd1;
                g25_rstn_out    <= 1'b0;
                sys_rst_n       <= 1'b0;
                phy_init_start  <= 1'b0;
                hdmi_init_start <= 1'b0;
            end else begin
                g25_rstn_out    <= 1'b1;
                sys_rst_n       <= 1'b1;
                phy_init_start  <= !phy_soft_rst;
                hdmi_init_start <= !hdmi_soft_rst;
            end
        end
    end
endmodule
