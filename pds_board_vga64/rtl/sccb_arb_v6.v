// =============================================================================
// sccb_arb_v6.v — OmniStereo-PG200 v6 双摄 SCCB 仲裁与 VTS 闭环微调驱动器 (Stage-B)
//
// 职责:
//   - 仲裁初始化器 (ov5640_dual_init_sync) 与运行期 VTS 追赶请求 (stereo_sync_align.vts_adj_req)
//   - 上电初始化阶段优先由 init 独占总线; init_done=1 后自动将 VTS 调节 (0x380E/0x380F)
//     翻译为严格带 ACK/timeout 校验的双字节 SCCB 写事务, 严禁总线冲突!
// =============================================================================
module sccb_arb_v6 (
    input  wire        clk,
    input  wire        rst_n,

    input  wire        init_done,
    input  wire        vts_adj_req,
    input  wire        vts_adj_cam_sel, // 0=cam1(bus1), 1=cam2(bus2)
    input  wire [15:0] vts_adj_val,

    // Downstream single SCCB transaction port (connects to i2c_master when init_done=1)
    output reg         vts_cmd_valid,
    output reg         vts_cmd_cam_sel,
    output reg  [15:0] vts_cmd_reg_addr,
    output reg  [7:0]  vts_cmd_reg_data,
    input  wire        vts_cmd_done,
    input  wire        vts_cmd_ack_err,

    output reg  [15:0] stat_vts_applied,
    output reg  [15:0] stat_vts_errs
);
    localparam [1:0] S_IDLE = 2'd0, S_HI = 2'd1, S_LO = 2'd2;
    reg [1:0]  st;
    reg        lat_cam;
    reg [15:0] lat_val;

    always @(posedge clk) begin
        if (!rst_n) begin
            st <= S_IDLE; lat_cam <= 1'b0; lat_val <= 16'd0;
            vts_cmd_valid <= 1'b0; vts_cmd_cam_sel <= 1'b0;
            vts_cmd_reg_addr <= 16'h380E; vts_cmd_reg_data <= 8'd0;
            stat_vts_applied <= 16'd0; stat_vts_errs <= 16'd0;
        end else begin
            vts_cmd_valid <= 1'b0;
            case (st)
                S_IDLE: begin
                    if (init_done && vts_adj_req) begin
                        lat_cam          <= vts_adj_cam_sel;
                        lat_val          <= vts_adj_val;
                        vts_cmd_valid    <= 1'b1;
                        vts_cmd_cam_sel  <= vts_adj_cam_sel;
                        vts_cmd_reg_addr <= 16'h380E; // TIMING VTS[15:8]
                        vts_cmd_reg_data <= vts_adj_val[15:8];
                        st               <= S_HI;
                    end
                end
                S_HI: begin
                    if (vts_cmd_done) begin
                        if (vts_cmd_ack_err) begin
                            stat_vts_errs <= stat_vts_errs + 16'd1;
                            st            <= S_IDLE;
                        end else begin
                            vts_cmd_valid    <= 1'b1;
                            vts_cmd_cam_sel  <= lat_cam;
                            vts_cmd_reg_addr <= 16'h380F; // TIMING VTS[7:0]
                            vts_cmd_reg_data <= lat_val[7:0];
                            st               <= S_LO;
                        end
                    end
                end
                S_LO: begin
                    if (vts_cmd_done) begin
                        if (vts_cmd_ack_err) stat_vts_errs    <= stat_vts_errs + 16'd1;
                        else                 stat_vts_applied <= stat_vts_applied + 16'd1;
                        st <= S_IDLE;
                    end
                end
                default: st <= S_IDLE;
            endcase
        end
    end
endmodule
