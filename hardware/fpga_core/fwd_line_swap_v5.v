// =============================================================================
// fwd_line_swap_v5.v — OmniStereo-PG200 v5 单行交替地址反扫缓存 (P1.2)
//
// 架构创新 (直接将 720p D96 fwd_buf 从 161 块 DRM36K 砍半至 ~81 块!):
//   - 单行深度 IMG_W 的 100% 同步 1R1W BRAM (不再使用双行乒乓!)
//   - 偶数行 (row_par=0) 顺扫地址 0 -> W-1; 奇数行 (row_par=1) 顺扫地址 W-1 -> 0
//   - 在新行第 i 拍读取 cur_addr 时, 恰恰以严格反序 (W-1 -> 0) 读出上一行像素!
//   - T 拍同步读上一行, T+1 拍延迟写当前行 (wr_pend), 消除所有同拍 BRAM 读写碰撞!
//   - 行尾与下一行首像素必然命中同一物理地址 (W-1 或 0):
//       通过 wr_pend_bypass 直接旁路最新待写数据至读输出, 0 气泡、不依赖 read-first!
//   - 首行 (y==0) 禁止发出无效旧行; 末行 (y==H-1) 自动触发 W 拍无写反扫排空!
//   - 完整支持任意 in_valid 气泡、背靠背无行隙、多帧连续与复位!
// =============================================================================
module fwd_line_swap_v5 #(
    parameter IMG_W        = 1280,
    parameter IMG_H        = 720,
    parameter ENTRY_W      = 1448,
    parameter DRAIN_STRIDE = 1    // 1: II=1排空; 2: II=2排空(适配v5 II=2反扫反馈)
)(
    input  wire               clk,
    input  wire               rst_n,

    input  wire               in_valid,
    input  wire               in_sof,
    input  wire [ENTRY_W-1:0] in_data,

    output reg                out_valid,
    output reg                out_sof,
    output reg                out_eol,
    output reg  [11:0]        out_rev_x,   // 反扫真实列坐标: W-1 递减至 0
    output reg  [11:0]        out_rev_y,   // 反扫真实行坐标: 0 递增至 H-1
    output reg  [ENTRY_W-1:0] out_data,
    output wire               busy_drain
);
    localparam integer AW = (IMG_W <= 16)   ? 4  :
                            (IMG_W <= 32)   ? 5  :
                            (IMG_W <= 64)   ? 6  :
                            (IMG_W <= 128)  ? 7  :
                            (IMG_W <= 256)  ? 8  :
                            (IMG_W <= 512)  ? 9  :
                            (IMG_W <= 1024) ? 10 : 11;

    (* syn_ramstyle = "block_ram" *) reg [ENTRY_W-1:0] line_ram [0:IMG_W-1];

    // 1-cycle pending write registers (T+1 write ensures T-cycle read sees prior row cleanly!)
    reg               wr_pend_v;
    reg [AW-1:0]      wr_pend_addr;
    reg [ENTRY_W-1:0] wr_pend_data;

    reg [11:0]        wr_x, wr_y;
    reg               drain_act;
    reg               drain_phase;
    reg [11:0]        drain_i;
    reg               drain_par;
    reg [11:0]        drain_y;

    assign busy_drain = drain_act;

    wire [11:0] eff_x = (in_valid && in_sof) ? 12'd0 : wr_x;
    wire [11:0] eff_y = (in_valid && in_sof) ? 12'd0 : wr_y;
    wire        eff_par = eff_y[0];

    // Current cycle physical address
    wire        step_in    = in_valid;
    wire        step_drain = !in_valid && drain_act && ((DRAIN_STRIDE <= 1) || !drain_phase);
    wire [11:0] addr_in_12 = eff_par   ? (IMG_W - 1 - eff_x)   : eff_x;
    wire [11:0] addr_dr_12 = drain_par ? (IMG_W - 1 - drain_i) : drain_i;
    wire [AW-1:0] rd_addr  = step_in ? addr_in_12[AW-1:0] : addr_dr_12[AW-1:0];

    // Bypass check: when current read address hits the pending write from T-1
    // (happens naturally at row boundary: last pixel of row y == first pixel of row y+1!)
    wire        rd_hit_pend = wr_pend_v && (wr_pend_addr == rd_addr);

    // Emit previous row when y >= 1 during input, OR during final-row drain!
    wire        emit_from_in = step_in && (eff_y > 12'd0);
    wire        emit_now     = emit_from_in || step_drain;
    wire [11:0] cur_rev_x    = step_in ? (IMG_W - 1 - eff_x) : (IMG_W - 1 - drain_i);
    wire [11:0] cur_rev_y    = step_in ? (eff_y - 12'd1)     : drain_y;
    wire        cur_rev_sof  = (cur_rev_y == 12'd0) && (cur_rev_x == IMG_W - 1);
    wire        cur_rev_eol  = (cur_rev_x == 12'd0);

    // Synchronous 1R1W BRAM + registered bypass mux stage
    reg [ENTRY_W-1:0] ram_q;
    reg               d1_emit, d1_sof, d1_eol, d1_bypass;
    reg [11:0]        d1_rx, d1_ry;
    reg [ENTRY_W-1:0] d1_byp_data;

    always @(posedge clk) begin
        if (wr_pend_v)
            line_ram[wr_pend_addr] <= wr_pend_data;
        if (emit_now && !rd_hit_pend)
            ram_q <= line_ram[rd_addr];
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            wr_pend_v    <= 1'b0;
            wr_pend_addr <= {AW{1'b0}};
            wr_pend_data <= {ENTRY_W{1'b0}};
            wr_x         <= 12'd0;
            wr_y         <= 12'd0;
            drain_act    <= 1'b0;
            drain_phase  <= 1'b0;
            drain_i      <= 12'd0;
            drain_par    <= 1'b0;
            drain_y      <= 12'd0;
            d1_emit      <= 1'b0;
            d1_sof       <= 1'b0;
            d1_eol       <= 1'b0;
            d1_bypass    <= 1'b0;
            d1_rx        <= 12'd0;
            d1_ry        <= 12'd0;
            d1_byp_data  <= {ENTRY_W{1'b0}};
            out_valid    <= 1'b0;
            out_sof      <= 1'b0;
            out_eol      <= 1'b0;
            out_rev_x    <= 12'd0;
            out_rev_y    <= 12'd0;
            out_data     <= {ENTRY_W{1'b0}};
        end else begin
            // ---- Stage 0 -> 1: Schedule T+1 write & capture read metadata ----
            if (step_in) begin
                wr_pend_v    <= 1'b1;
                wr_pend_addr <= addr_in_12[AW-1:0];
                wr_pend_data <= in_data;

                if (eff_x == IMG_W - 1) begin
                    wr_x <= 12'd0;
                    if (eff_y == IMG_H - 1) begin
                        wr_y        <= 12'd0;
                        drain_act   <= 1'b1;
                        drain_phase <= 1'b1; // 1-cycle gap before first II=2 drain beat
                        drain_i     <= 12'd0;
                        drain_par   <= ~eff_par; // Opposite parity reads final row in reverse W-1..0!
                        drain_y     <= eff_y;
                    end else begin
                        wr_y        <= eff_y + 12'd1;
                        drain_act   <= 1'b0;
                        drain_phase <= 1'b0;
                    end
                end else begin
                    wr_x <= eff_x + 12'd1;
                    wr_y <= eff_y;
                end
            end else begin
                wr_pend_v <= 1'b0;
                if (drain_act) begin
                    drain_phase <= ~drain_phase;
                    if (step_drain) begin
                        if (drain_i == IMG_W - 1) begin
                            drain_act   <= 1'b0;
                            drain_phase <= 1'b0;
                            drain_i     <= 12'd0;
                        end else begin
                            drain_i <= drain_i + 12'd1;
                        end
                    end
                end
            end

            // Stage 1: Capture read control & bypass payload
            d1_emit     <= emit_now;
            d1_sof      <= cur_rev_sof;
            d1_eol      <= cur_rev_eol;
            d1_rx       <= cur_rev_x;
            d1_ry       <= cur_rev_y;
            d1_bypass   <= rd_hit_pend;
            d1_byp_data <= wr_pend_data;

            // Stage 2: Dedicated fabric output FF (guarantees clean BRAM->FF isolation!)
            out_valid <= d1_emit;
            out_sof   <= d1_sof;
            out_eol   <= d1_eol;
            out_rev_x <= d1_rx;
            out_rev_y <= d1_ry;
            out_data  <= d1_bypass ? d1_byp_data : ram_q;
        end
    end
endmodule
