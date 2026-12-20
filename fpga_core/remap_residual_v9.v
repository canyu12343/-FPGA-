// Q8 residual rectifier candidate. Never load a Q12.4 absolute address map.
// The node interpolator receives signed words in 1/256 pixel displacements.
// Its rounding is independent of the binary point. The query pixel counter
// restores integer coordinates locally; a missing SOF or EOL invalidates the
// remaining queries until a fresh SOF. Only the final intensity is rounded.
// The bank layout and row scoreboard follow remap_bilinear.v v5. Preserve
// the legacy module and projects for bitstream reproducibility.
// IMG_W must be even, 2..2048. BUF_ROWS must be an even power of two.
module remap_residual_v9 #(
    parameter IMG_W    = 640,
    parameter IMG_H    = 480,
    parameter BUF_ROWS = 64
)(
    input  wire        clk,
    input  wire        rst_n,

    input  wire        in_valid,
    input  wire        in_sof,
    input  wire        in_eol,
    input  wire [7:0]  in_data,

    input  wire        qry_valid,
    input  wire        qry_sof,
    input  wire        qry_eol,
    input  wire signed [15:0] qry_dx_q8,
    input  wire signed [15:0] qry_dy_q8,

    output reg         out_valid,
    output reg         out_sof,
    output reg         out_eol,
    output reg  [7:0]  out_data,
    output reg         out_rect_valid,
    output reg  [31:0] out_miss_cnt,
    output reg  [31:0] out_poison_cnt,
    output reg  [31:0] out_coll_cnt,
    output reg         out_sync_fault
);
    localparam HALF_W     = IMG_W >> 1;
    localparam HALF_ROWS  = BUF_ROWS >> 1;
    localparam BANK_DEPTH = HALF_W * HALF_ROWS;

    reg [11:0] wr_x, wr_y, row_col_cnt;
    reg [15:0] cur_epoch;
    reg [11:0] slot_abs_y  [0:BUF_ROWS-1];
    reg [15:0] slot_epoch  [0:BUF_ROWS-1];
    reg        slot_valid  [0:BUF_ROWS-1];
    reg        slot_poison [0:BUF_ROWS-1];

    wire [11:0] eff_wr_x = in_sof ? 12'd0 : wr_x;
    wire [11:0] eff_wr_y = in_sof ? 12'd0 : wr_y;
    wire [11:0] wr_y_mod = eff_wr_y % BUF_ROWS;
    wire [1:0]  wr_bank  = {eff_wr_y[0], eff_wr_x[0]};
    wire [19:0] wr_addr  = (wr_y_mod >> 1) * HALF_W + (eff_wr_x >> 1);
    wire [15:0] next_epoch = cur_epoch + 16'd1;
    wire wr_start = in_valid && in_sof;
    reg writer_live;
    wire unexpected_write = in_valid && !in_sof && !writer_live;
    wire invalidate = wr_start || unexpected_write;
    always @(posedge clk) begin
        if (!rst_n) writer_live <= 1'b0;
        else if (wr_start) writer_live <= 1'b1;
        else if (in_valid && (in_eol || eff_wr_x == IMG_W-1) &&
                 eff_wr_y == IMG_H-1) writer_live <= 1'b0;
    end

    (* syn_ramstyle = "block_ram" *) reg [7:0] bank00 [0:BANK_DEPTH-1];
    (* syn_ramstyle = "block_ram" *) reg [7:0] bank01 [0:BANK_DEPTH-1];
    (* syn_ramstyle = "block_ram" *) reg [7:0] bank10 [0:BANK_DEPTH-1];
    (* syn_ramstyle = "block_ram" *) reg [7:0] bank11 [0:BANK_DEPTH-1];

    integer ri;
    always @(posedge clk) begin
        if (!rst_n) begin
            wr_x <= 12'd0; wr_y <= 12'd0; row_col_cnt <= 12'd0;
            cur_epoch <= 16'd0;
            out_poison_cnt <= 32'd0;
            for (ri = 0; ri < BUF_ROWS; ri = ri + 1) begin
                slot_abs_y[ri]  <= 12'hFFF;
                slot_epoch[ri]  <= 16'd0;
                slot_valid[ri]  <= 1'b0;
                slot_poison[ri] <= 1'b0;
            end
        end else if (unexpected_write) begin
            out_poison_cnt <= out_poison_cnt + 32'd1;
        end else if (in_valid) begin
            if (in_sof) begin
                cur_epoch <= next_epoch;
                for (ri = 0; ri < BUF_ROWS; ri = ri + 1) begin
                    slot_valid[ri]  <= 1'b0;
                    slot_poison[ri] <= 1'b0;
                end
                slot_abs_y[0] <= 12'd0;
                slot_epoch[0] <= next_epoch;
                if (in_eol) begin
                    if (IMG_W == 1) begin
                        slot_valid[0]  <= 1'b1;
                        slot_poison[0] <= 1'b0;
                    end else begin
                        slot_valid[0]  <= 1'b0;
                        slot_poison[0] <= 1'b1;
                        out_poison_cnt <= out_poison_cnt + 32'd1;
                    end
                    wr_x        <= 12'd0;
                    wr_y        <= (IMG_H > 1) ? 12'd1 : 12'd0;
                    row_col_cnt <= 12'd0;
                end else begin
                    slot_valid[0]  <= 1'b0;
                    slot_poison[0] <= 1'b0;
                    wr_x           <= 12'd1;
                    wr_y           <= 12'd0;
                    row_col_cnt    <= 12'd1;
                end
            end else begin
                if (eff_wr_x == 12'd0) begin
                    slot_valid[wr_y_mod]  <= 1'b0;
                    slot_poison[wr_y_mod] <= 1'b0;
                    slot_abs_y[wr_y_mod]  <= eff_wr_y;
                    slot_epoch[wr_y_mod]  <= cur_epoch;
                end

                if (in_eol) begin
                    // 完整 EOL 提交: 必须恰好写满 0..IMG_W-1 且连续列计数吻合!
                    if ((eff_wr_x == IMG_W - 1) && (row_col_cnt == IMG_W - 1)) begin
                        slot_abs_y[wr_y_mod]  <= eff_wr_y;
                        slot_epoch[wr_y_mod]  <= cur_epoch;
                        slot_valid[wr_y_mod]  <= 1'b1;
                        slot_poison[wr_y_mod] <= 1'b0;
                    end else begin
                        // 短行 (提前 EOL): 显式 poison 禁止命中!
                        slot_valid[wr_y_mod]  <= 1'b0;
                        slot_poison[wr_y_mod] <= 1'b1;
                        out_poison_cnt        <= out_poison_cnt + 32'd1;
                    end
                    wr_x        <= 12'd0;
                    wr_y        <= (eff_wr_y == IMG_H - 1) ? 12'd0 : (eff_wr_y + 12'd1);
                    row_col_cnt <= 12'd0;
                end else if (eff_wr_x == IMG_W - 1) begin
                    // 缺 EOL 异常行: poison 并强制换行!
                    slot_valid[wr_y_mod]  <= 1'b0;
                    slot_poison[wr_y_mod] <= 1'b1;
                    out_poison_cnt        <= out_poison_cnt + 32'd1;
                    wr_x                  <= 12'd0;
                    wr_y                  <= (eff_wr_y == IMG_H - 1) ? 12'd0 : (eff_wr_y + 12'd1);
                    row_col_cnt           <= 12'd0;
                end else begin
                    wr_x        <= eff_wr_x + 12'd1;
                    row_col_cnt <= row_col_cnt + 12'd1;
                end
            end

            if (wr_addr < BANK_DEPTH) begin
                case (wr_bank)
                    2'b00: bank00[wr_addr] <= in_data;
                    2'b01: bank01[wr_addr] <= in_data;
                    2'b10: bank10[wr_addr] <= in_data;
                    2'b11: bank11[wr_addr] <= in_data;
                endcase
            end
        end
    end

    // Query coordinates are in the *output raster*. A negative signed
    // residual has a floor in bits 15:8 and a non-negative fraction in 7:0.
    // Example: -1 code means -1 pixel plus 255/256 pixel.
    reg [11:0] raster_x, raster_y;
    reg raster_live, written_sof, query_seen;
    wire [11:0] u = qry_sof ? 12'd0 : raster_x;
    wire [11:0] v = qry_sof ? 12'd0 : raster_y;
    wire final_col = (u == IMG_W-1);
    wire final_row = (v == IMG_H-1);
    wire sync_ok = written_sof && !out_sync_fault &&
                   (qry_sof ? !query_seen : raster_live) && (qry_eol == final_col);
    // Clear stale queries on a new sensor frame, even if the old slot has
    // already been read. Keep token latency so invalid pixels stay aligned.
    always @(posedge clk) begin
        if (!rst_n || invalidate) begin
            raster_x <= 12'd0;
            raster_y <= 12'd0;
            raster_live <= 1'b0;
            written_sof <= rst_n && wr_start;
            query_seen <= 1'b0;
            out_sync_fault <= rst_n && unexpected_write;
        end else if (qry_valid) begin
            query_seen <= 1'b1;
            if (!sync_ok) out_sync_fault <= 1'b1;
            raster_live <= sync_ok && !(final_col && final_row);
            raster_x <= final_col ? 12'd0 : u+12'd1;
            raster_y <= final_col ? (final_row ? 12'd0 : v+12'd1) : v;
        end
    end
    wire signed [12:0] dx_i = {{5{qry_dx_q8[15]}},qry_dx_q8[15:8]};
    wire signed [12:0] dy_i = {{5{qry_dy_q8[15]}},qry_dy_q8[15:8]};
    wire signed [12:0] ix_s = $signed({1'b0,u}) + dx_i;
    wire signed [12:0] iy_s = $signed({1'b0,v}) + dy_i;
    wire [7:0] ax_s = qry_dx_q8[7:0];
    wire [7:0] ay_s = qry_dy_q8[7:0];

    // 四邻域全部严格落在 [0..IMG_W-1] x [0..IMG_H-1]
    wire in_bounds_w = (ix_s >= 0) && (ix_s < (IMG_W - 1)) &&
                       (iy_s >= 0) && (iy_s < (IMG_H - 1));

    wire [11:0] ix_c = (ix_s < 0) ? 12'd0 : ((ix_s >= IMG_W - 1) ? (IMG_W - 2) : ix_s[11:0]);
    wire [11:0] iy_c = (iy_s < 0) ? 12'd0 : ((iy_s >= IMG_H - 1) ? (IMG_H - 2) : iy_s[11:0]);

    wire [11:0] x_even_w     = ix_c[0] ? (ix_c + 12'd1) : ix_c;
    wire [11:0] x_odd_w      = ix_c[0] ? ix_c           : (ix_c + 12'd1);
    wire [11:0] y_even_raw_w = iy_c[0] ? (iy_c + 12'd1) : iy_c;
    wire [11:0] y_odd_raw_w  = iy_c[0] ? iy_c           : (iy_c + 12'd1);
    wire [11:0] y_even_mod_w = y_even_raw_w % BUF_ROWS;
    wire [11:0] y_odd_mod_w  = y_odd_raw_w  % BUF_ROWS;

    wire q0_coll_in = in_valid && (in_sof || (wr_y_mod == y_even_mod_w) || (wr_y_mod == y_odd_mod_w));

    reg        q0_valid, q0_sof, q0_eol, q0_ib, q0_ix0, q0_iy0, q0_coll;
    reg [7:0]  q0_ax, q0_ay;
    reg [11:0] q0_x_even, q0_x_odd, q0_y_even_raw, q0_y_odd_raw, q0_y_even_mod, q0_y_odd_mod;

    always @(posedge clk) begin
        if (!rst_n) begin
            q0_valid <= 1'b0; q0_sof <= 1'b0; q0_eol <= 1'b0;
            q0_ib <= 1'b0; q0_ix0 <= 1'b0; q0_iy0 <= 1'b0; q0_coll <= 1'b0;
            q0_ax <= 8'd0; q0_ay <= 8'd0;
            q0_x_even <= 12'd0; q0_x_odd <= 12'd0;
            q0_y_even_raw <= 12'd0; q0_y_odd_raw <= 12'd0;
            q0_y_even_mod <= 12'd0; q0_y_odd_mod <= 12'd0;
        end else begin
            q0_valid      <= qry_valid;
            q0_sof        <= qry_sof;
            q0_eol        <= qry_eol;
            q0_ib         <= sync_ok && in_bounds_w;
            q0_ix0        <= ix_c[0];
            q0_iy0        <= iy_c[0];
            q0_coll       <= q0_coll_in;
            q0_ax         <= ax_s;
            q0_ay         <= ay_s;
            q0_x_even     <= x_even_w;
            q0_x_odd      <= x_odd_w;
            q0_y_even_raw <= y_even_raw_w;
            q0_y_odd_raw  <= y_odd_raw_w;
            q0_y_even_mod <= y_even_mod_w;
            q0_y_odd_mod  <= y_odd_mod_w;
        end
    end

    // ---- Stage 1: 纯本地寄存地址 -> Epoch/Poison/同槽碰撞校验 + 同步读 4 Bank ----
    // 同槽读写碰撞检测 (覆盖 Q0 同拍查询碰撞 + S1 BRAM 实读碰撞 + 新帧 in_sof 清空!)
    wire slot_coll_s1 = in_valid && (in_sof || (wr_y_mod == q0_y_even_mod) || (wr_y_mod == q0_y_odd_mod));
    wire slot_coll_w  = q0_coll || slot_coll_s1;

    wire cov_even_ok = slot_valid[q0_y_even_mod] && !slot_poison[q0_y_even_mod] &&
                       (slot_epoch[q0_y_even_mod] == cur_epoch) &&
                       (slot_abs_y[q0_y_even_mod] == q0_y_even_raw);
    wire cov_odd_ok  = slot_valid[q0_y_odd_mod]  && !slot_poison[q0_y_odd_mod]  &&
                       (slot_epoch[q0_y_odd_mod]  == cur_epoch) &&
                       (slot_abs_y[q0_y_odd_mod]  == q0_y_odd_raw);
    wire row_cov_ok  = cov_even_ok && cov_odd_ok && !slot_coll_w && !unexpected_write;

    wire [19:0] raddr_00 = (q0_y_even_mod >> 1) * HALF_W + (q0_x_even >> 1);
    wire [19:0] raddr_01 = (q0_y_even_mod >> 1) * HALF_W + (q0_x_odd  >> 1);
    wire [19:0] raddr_10 = (q0_y_odd_mod  >> 1) * HALF_W + (q0_x_even >> 1);
    wire [19:0] raddr_11 = (q0_y_odd_mod  >> 1) * HALF_W + (q0_x_odd  >> 1);

    reg [7:0]  rd_b00, rd_b01, rd_b10, rd_b11;
    reg        s1_valid, s1_sof, s1_eol, s1_ib, s1_cov, s1_coll, s1_ix0, s1_iy0;
    reg [7:0]  s1_ax, s1_ay;

    always @(posedge clk) begin
        if (!rst_n) begin
            s1_valid <= 1'b0; s1_sof <= 1'b0; s1_eol <= 1'b0;
            s1_ib <= 1'b0; s1_cov <= 1'b0; s1_coll <= 1'b0; s1_ix0 <= 1'b0; s1_iy0 <= 1'b0;
            s1_ax <= 8'd0; s1_ay <= 8'd0;
            rd_b00 <= 8'd0; rd_b01 <= 8'd0; rd_b10 <= 8'd0; rd_b11 <= 8'd0;
        end else begin
            s1_valid <= q0_valid;
            s1_sof   <= q0_sof;
            s1_eol   <= q0_eol;
            s1_ib    <= q0_ib;
            s1_cov   <= row_cov_ok;
            s1_coll  <= slot_coll_w;
            s1_ix0   <= q0_ix0;
            s1_iy0   <= q0_iy0;
            s1_ax    <= q0_ax;
            s1_ay    <= q0_ay;
            rd_b00   <= bank00[raddr_00];
            rd_b01   <= bank01[raddr_01];
            rd_b10   <= bank10[raddr_10];
            rd_b11   <= bank11[raddr_11];
        end
    end

    // ---- Stage 2: 对齐 2x2 邻域与双线性权重乘积 ----
    wire [7:0] p00_w = (!s1_iy0 && !s1_ix0) ? rd_b00 :
                       (!s1_iy0 &&  s1_ix0) ? rd_b01 :
                       ( s1_iy0 && !s1_ix0) ? rd_b10 : rd_b11;
    wire [7:0] p01_w = (!s1_iy0 && !s1_ix0) ? rd_b01 :
                       (!s1_iy0 &&  s1_ix0) ? rd_b00 :
                       ( s1_iy0 && !s1_ix0) ? rd_b11 : rd_b10;
    wire [7:0] p10_w = (!s1_iy0 && !s1_ix0) ? rd_b10 :
                       (!s1_iy0 &&  s1_ix0) ? rd_b11 :
                       ( s1_iy0 && !s1_ix0) ? rd_b00 : rd_b01;
    wire [7:0] p11_w = (!s1_iy0 && !s1_ix0) ? rd_b11 :
                       (!s1_iy0 &&  s1_ix0) ? rd_b10 :
                       ( s1_iy0 && !s1_ix0) ? rd_b01 : rd_b00;

    // Exact horizontal numerators lie in [0, 255*256]. There is no
    // intermediate truncation. Weights and intensity are unsigned.
    wire [8:0] wx0 = 9'd256 - {1'b0,s1_ax};
    wire [8:0] wx1 = {1'b0,s1_ax};
    wire [16:0] n00 = wx0 * p00_w;
    wire [16:0] n01 = wx1 * p01_w;
    wire [16:0] n10 = wx0 * p10_w;
    wire [16:0] n11 = wx1 * p11_w;
    wire [16:0] top_pair = n00 + n01;
    wire [16:0] bot_pair = n10 + n11;
    reg [15:0] top_pix,bot_pix;
    reg [7:0] s2_ay;
    reg        s2_valid, s2_sof, s2_eol, s2_ib, s2_cov, s2_coll;
    always @(posedge clk) begin
        if (!rst_n) begin
            s2_valid <= 1'b0; s2_sof <= 1'b0; s2_eol <= 1'b0;
            s2_ib <= 1'b0; s2_cov <= 1'b0; s2_coll <= 1'b0;
            top_pix <= 16'd0; bot_pix <= 16'd0; s2_ay <= 8'd0;
        end else begin
            s2_valid <= s1_valid;
            s2_sof <= s1_sof;
            s2_eol <= s1_eol;
            s2_ib <= s1_ib;
            s2_cov <= s1_cov && !invalidate;
            s2_coll <= s1_coll || invalidate;
            top_pix <= top_pair[15:0];
            bot_pix <= bot_pair[15:0];
            s2_ay <= s1_ay;
        end
    end
    // Vertical blend spans at most 255*65536. The rounded value always
    // fits an unsigned byte. The pipeline depth is unchanged from Q4.
    wire [8:0] wy0 = 9'd256 - {1'b0,s2_ay};
    wire [8:0] wy1 = {1'b0,s2_ay};
    wire [24:0] top_product = top_pix * wy0;
    wire [24:0] bot_product = bot_pix * wy1;
    wire [24:0] blended = top_product + bot_product + 25'd32768;
    always @(posedge clk) begin
        if (!rst_n) begin
            out_valid <= 1'b0; out_sof <= 1'b0; out_eol <= 1'b0;
            out_data <= 8'd0; out_rect_valid <= 1'b0;
            out_miss_cnt <= 32'd0; out_coll_cnt <= 32'd0;
        end else begin
            out_valid <= s2_valid;
            out_sof <= s2_valid && s2_sof;
            out_eol <= s2_valid && s2_eol;
            if (!s2_valid || !s2_ib || !s2_cov || invalidate) begin
                out_data <= 8'd0;
                out_rect_valid <= 1'b0;
                if (s2_valid && s2_ib && (!s2_cov || invalidate)) begin
                    out_miss_cnt <= out_miss_cnt + 32'd1;
                    if (s2_coll || invalidate) out_coll_cnt <= out_coll_cnt + 32'd1;
                end
            end else begin
                out_rect_valid <= 1'b1;
                out_data <= blended[23:16];
            end
        end
    end
endmodule

