// =============================================================================
// ccl_3d_locator.v — v5 零死循环 / 4 级流水 II=1 / 粘滞过载保护 255 标签 RLE-CCL
//
// 全面落实 v5 P0.1:
//   1) 修复 255 标签死循环: pick_k 扩为 9-bit, 比较 <= {1'b0, max_alloc_lbl}, 地址取 pick_k[7:0]
//   2) 4 级流水 II=1 同步 BRAM 统计更新 (C0 Pop -> C1 Addr/Mul -> C2 Bypass+Acc -> C3 WriteBack),
//      带最近 2 拍同标签前递 (c3/c4 forwarding), 吞吐 1 run/clk (2x 最坏到达率 1 run/2clk!)
//   3) 根除 run_fifo / eq_fifo 静默溢出:
//      - run_fifo=1024 项, eq_fifo=2048 项 (仅 1 块 DRM36K, 轻松吃下 >512 项等价桥!)
//      - 新增粘滞错误标志 {uf_err, ef_ovf, rf_ovf, lbl_ovf} 与 out_frame_invalid
//      - 任一溢出或并查集越界时, 严格禁止发布 out_found/out_obj_valid, 且不污染 IIR 历史!
//   4) 位宽升级支持 1280x720 D96 Q6:
//      - area: u20 (max 921,600), sumx/sumy: u32, sumd: u34 (max 7.55e9), run_sumd: u28
//      - 共享除法器扩至 56-bit (兼容 FB_MM_Q4=281280 及 FB_MM_Q6=2250240)
//   5) 严格向下兼容 v4 全部端口与旧 Testbench!
// =============================================================================
module ccl_3d_locator #(
    parameter IMG_W         = 640,
    parameter IMG_H         = 480,
    parameter FX_INT        = 586,
    parameter FY_INT        = 586,
    parameter CX_INT        = 320,
    parameter CY_INT        = 240,
    parameter FB_MM_Q4        = 281280,
    parameter USE_PLANE_SUB   = 0,
    parameter USE_EXTERNAL_FG = 0,  // 1: use external in_fg from plane_gate_v5 (avoids double-gating!)
    parameter RUN_FIFO_AW     = 10, // 1024 entries
    parameter EQ_FIFO_AW      = 11  // 2048 entries (>512 bridges zero-overflow!)
)(
    input  wire        clk,
    input  wire        rst_n,

    input  wire        in_valid,
    input  wire        in_sof,
    input  wire        in_eol,
    input  wire [15:0] in_disp_q4,
    input  wire        in_fg,

    input  wire [15:0] cfg_d_min_q4,
    input  wire [15:0] cfg_d_max_q4,
    input  wire [15:0] cfg_min_area,
    input  wire        cfg_iir_en,

    // 2D 视差平面扣桌配置
    input  wire               cfg_plane_en,
    input  wire signed [23:0] cfg_plane_a_q16,
    input  wire signed [23:0] cfg_plane_b_q16,
    input  wire signed [31:0] cfg_plane_c_q16,
    input  wire [15:0]        cfg_plane_margin_q4,

    // 主目标 (TOP-1) 兼容输出
    output reg         out_valid,
    output reg         out_found,
    output reg  [11:0] out_x0,
    output reg  [11:0] out_y0,
    output reg  [11:0] out_x1,
    output reg  [11:0] out_y1,
    output reg  [19:0] out_area,
    output reg  signed [31:0] out_x_mm,
    output reg  signed [31:0] out_y_mm,
    output reg  signed [31:0] out_z_mm,

    // TOP-4 并行多目标 3D 打包输出 + v5 溢出/无效帧诊断
    output reg  [3:0]   out_obj_valid,
    output reg  [47:0]  out_obj_x0,
    output reg  [47:0]  out_obj_y0,
    output reg  [47:0]  out_obj_x1,
    output reg  [47:0]  out_obj_y1,
    output reg  [79:0]  out_obj_area,
    output reg  [127:0] out_obj_x_mm,
    output reg  [127:0] out_obj_y_mm,
    output reg  [127:0] out_obj_z_mm,
    output reg          out_lbl_overflow,
    output reg          out_frame_invalid,
    output reg  [3:0]   out_err_flags,    // [3]=uf_err, [2]=ef_ovf, [1]=rf_ovf, [0]=lbl_ovf
    output reg  [19:0]  out_fg_pix_cnt,
    output wire         out_ccl_done,
    output wire         out_frame_error,
    output wire         out_result_valid
);
    assign out_ccl_done     = out_valid;
    assign out_frame_error  = out_frame_invalid;
    assign out_result_valid = out_valid && !out_frame_invalid;
    localparam [8:0] MAX_LBL    = 9'd255;
    localparam integer RF_DEPTH = (1 << RUN_FIFO_AW);
    localparam integer EF_DEPTH = (1 << EQ_FIFO_AW);
    localparam [RUN_FIFO_AW:0] RF_LIMIT = RF_DEPTH - 4;
    localparam [EQ_FIFO_AW:0]  EF_LIMIT = EF_DEPTH - 4;

    // =========================================================================
    // Stage S0: 坐标计数 + 同步 1R1W 读 row_lbl + 零乘法 2D 视差平面累加
    // =========================================================================
    reg  [11:0] cur_x, cur_y;
    wire [11:0] x_eff = (in_valid && in_sof) ? 12'd0 : cur_x;
    wire [11:0] y_eff = (in_valid && in_sof) ? 12'd0 : cur_y;

    (* syn_ramstyle = "block_ram" *) reg [7:0] row_lbl [0:IMG_W-1];
    reg        row_we;
    reg [11:0] row_waddr;
    reg [7:0]  row_wdata;
    reg [7:0]  s1_up_raw;

    always @(posedge clk) begin
        if (row_we)
            row_lbl[row_waddr] <= row_wdata;
        if (in_valid)
            s1_up_raw <= row_lbl[x_eff];
    end

    reg signed [31:0] row_d_acc, pix_d_acc;
    wire signed [31:0] cur_plane_q16 = (in_valid && in_sof) ? cfg_plane_c_q16 :
                                       (x_eff == 12'd0)     ? row_d_acc       : pix_d_acc;
    wire signed [31:0] plane_rnd_q16 = cur_plane_q16 + 32'sd2048;
    wire signed [19:0] plane_d_q4_s  = plane_rnd_q16[31:12];
    wire signed [19:0] plane_thr_s   = plane_d_q4_s + $signed({4'd0, cfg_plane_margin_q4});
    wire [15:0] plane_thr_u16 = (plane_thr_s < 20'sd0)     ? 16'd0 :
                                (plane_thr_s > 20'sd65534) ? 16'd65534 : plane_thr_s[15:0];

    wire plane_active = (USE_PLANE_SUB != 0) ? cfg_plane_en : 1'b0;
    wire is_fg_int = (in_disp_q4 != 16'hFFFF) && (in_disp_q4 <= cfg_d_max_q4) &&
                     (plane_active ? (in_disp_q4 >= plane_thr_u16) : (in_disp_q4 >= cfg_d_min_q4));
    wire is_fg_w   = (USE_EXTERNAL_FG != 0) ? (in_fg && (in_disp_q4 != 16'hFFFF)) : is_fg_int;

    reg        s1_v, s1_sof, s1_eol, s1_fg, s1_frame_end;
    reg [11:0] s1_x, s1_y;
    reg [15:0] s1_disp;

    // =========================================================================
    // Stage S1 -> run_fifo + eq_fifo (100% 同步 1R1W BRAM)
    // Run entry: {lbl[7:0], x0[11:0], x1[11:0], y[11:0], area[11:0], sumx[21:0], sumd[27:0]} = 106b
    // =========================================================================
    localparam RUN_W = 106;
    (* syn_ramstyle = "block_ram" *) reg [RUN_W-1:0] run_fifo [0:RF_DEPTH-1];
    reg [RUN_FIFO_AW:0] rf_wr_ptr, rf_wr_commit, rf_rd_ptr;
    wire [RUN_FIFO_AW:0] rf_used  = rf_wr_ptr - rf_rd_ptr;
    wire                 rf_empty = (rf_wr_commit == rf_rd_ptr);
    wire                 rf_full  = (rf_used >= RF_LIMIT);
    reg                  rf_we;
    reg [RUN_FIFO_AW-1:0] rf_waddr;
    reg [RUN_W-1:0]      rf_wdata;
    reg [RUN_W-1:0]      rf_rdata;

    always @(posedge clk) begin
        if (rf_we)
            run_fifo[rf_waddr] <= rf_wdata;
        rf_rdata <= run_fifo[rf_rd_ptr[RUN_FIFO_AW-1:0]];
    end

    // Equivalence bridge FIFO: {lbl_a[7:0], lbl_b[7:0]} = 16b
    (* syn_ramstyle = "block_ram" *) reg [15:0] eq_fifo [0:EF_DEPTH-1];
    reg [EQ_FIFO_AW:0]  ef_wr_ptr, ef_wr_commit, ef_rd_ptr;
    wire [EQ_FIFO_AW:0] ef_used  = ef_wr_ptr - ef_rd_ptr;
    wire                ef_empty = (ef_wr_commit == ef_rd_ptr);
    wire                ef_full  = (ef_used >= EF_LIMIT);
    reg                 ef_we;
    reg [EQ_FIFO_AW-1:0] ef_waddr;
    reg [15:0]          ef_wdata;
    reg [15:0]          ef_rdata;

    always @(posedge clk) begin
        if (ef_we)
            eq_fifo[ef_waddr] <= ef_wdata;
        ef_rdata <= eq_fifo[ef_rd_ptr[EQ_FIFO_AW-1:0]];
    end

    // =========================================================================
    // 100% 同步 1R1W BRAM 统计表 stats_ram [0:255]
    //   [165:164]=sumd[33:32], [163:152]=x0(12b), [151:140]=y0(12b),
    //   [139:128]=x1(12b), [127:116]=y1(12b), [115:96]=area(20b),
    //   [95:64]=sumx(32b), [63:32]=sumy(32b), [31:0]=sumd[31:0]
    // =========================================================================
    localparam ST_W = 166;
    (* syn_ramstyle = "block_ram" *) reg [ST_W-1:0] stats_ram [0:255];
    reg        st_we;
    reg [7:0]  st_waddr;
    reg [7:0]  st_raddr_fsm;
    reg [ST_W-1:0] st_wdata, st_rdata;

    // 4-stage II=1 Run Consumer Pipeline Registers
    reg        c0_v, c1_v, c2_v, c3_v, c4_v;
    reg [RUN_W-1:0] c1_run, c2_run;
    reg [23:0] c1_sumy, c2_sumy;
    reg [7:0]  c3_lbl, c4_lbl;
    reg [ST_W-1:0] c3_wdata, c4_wdata;

    // 主控制器状态机
    localparam [3:0]
        M_SCAN       = 4'd0,
        M_DRAIN_RUN  = 4'd1,
        M_EQ_POP     = 4'd2,
        M_EQ_WAIT    = 4'd3,
        M_FIND_A_REQ = 4'd4,
        M_FIND_A_WT  = 4'd5,
        M_FIND_B_REQ = 4'd6,
        M_FIND_B_WT  = 4'd7,
        M_MRG_FIND   = 4'd8,
        M_MRG_FWT    = 4'd9,
        M_MRG_RD_SRC = 4'd10,
        M_MRG_RD_DST = 4'd11,
        M_MRG_WR_DST = 4'd12,
        M_PICK_SCAN  = 4'd13,
        M_DIV_LD     = 4'd14,
        M_DIV_WT     = 4'd15;

    reg [3:0]  mst;

    wire       run_pipe_mode = (mst == M_SCAN || mst == M_DRAIN_RUN);
    wire [7:0] c1_lbl_w      = c1_run[105:98];
    wire [7:0] st_raddr_mux  = run_pipe_mode ? c1_lbl_w : st_raddr_fsm;

    always @(posedge clk) begin
        if (st_we)
            stats_ram[st_waddr] <= st_wdata;
        st_rdata <= stats_ram[st_raddr_mux];
    end

    // 256 x 8b 同步 BRAM 并查集父指针表 eq_parent [0:255]
    (* syn_ramstyle = "block_ram" *) reg [7:0] eq_parent [0:255];
    reg       eq_we;
    reg [7:0] eq_waddr, eq_raddr;
    reg [7:0] eq_wdata, eq_rdata;

    always @(posedge clk) begin
        if (eq_we)
            eq_parent[eq_waddr] <= eq_wdata;
        eq_rdata <= eq_parent[eq_raddr];
    end

    // 单拍懒清空位图
    reg [255:0] lbl_inited;
    reg [255:0] eq_inited;

    // 游程前端标量状态
    reg        run_act;
    reg [7:0]  run_lbl;
    reg [7:0]  last_eq_up;
    reg [11:0] run_x0, run_x1, run_y;
    reg [11:0] run_area;
    reg [21:0] run_sumx;
    reg [27:0] run_sumd;
    reg [8:0]  next_new_lbl;
    reg [7:0]  max_alloc_lbl;
    reg        lbl_overflow_r, rf_overflow_r, ef_overflow_r, uf_err_r;
    reg [19:0] fg_pix_cnt_r;

    wire frame_invalid_w = lbl_overflow_r | rf_overflow_r | ef_overflow_r | uf_err_r;

    // 解包 c2_run 记录
    wire [7:0]  c2_lbl  = c2_run[105:98];
    wire [11:0] c2_x0   = c2_run[97:86];
    wire [11:0] c2_x1   = c2_run[85:74];
    wire [11:0] c2_y    = c2_run[73:62];
    wire [11:0] c2_area = c2_run[61:50];
    wire [21:0] c2_sumx = c2_run[49:28];
    wire [27:0] c2_sumd = c2_run[27:0];

    // C2 阶段前递选择 (最近两拍写回旁路 c3 -> c4 -> stats_ram)
    wire        c2_hit_c3   = c3_v && (c3_lbl == c2_lbl);
    wire        c2_hit_c4   = c4_v && (c4_lbl == c2_lbl);
    wire        c2_has_prev = c2_hit_c3 || c2_hit_c4 || lbl_inited[c2_lbl];
    wire [ST_W-1:0] c2_base = c2_hit_c3 ? c3_wdata :
                              c2_hit_c4 ? c4_wdata : st_rdata;

    wire [11:0] b_x0   = c2_base[163:152];
    wire [11:0] b_y0   = c2_base[151:140];
    wire [11:0] b_x1   = c2_base[139:128];
    wire [11:0] b_y1   = c2_base[127:116];
    wire [19:0] b_area = c2_base[115:96];
    wire [31:0] b_sumx = c2_base[95:64];
    wire [31:0] b_sumy = c2_base[63:32];
    wire [33:0] b_sumd = {c2_base[165:164], c2_base[31:0]};

    // 解包 stats_ram 读出 (供 EOF Merge / Pick 使用)
    wire [11:0] sr_x0   = st_rdata[163:152];
    wire [11:0] sr_y0   = st_rdata[151:140];
    wire [11:0] sr_x1   = st_rdata[139:128];
    wire [11:0] sr_y1   = st_rdata[127:116];
    wire [19:0] sr_area = st_rdata[115:96];
    wire [31:0] sr_sumx = st_rdata[95:64];
    wire [31:0] sr_sumy = st_rdata[63:32];
    wire [33:0] sr_sumd = {st_rdata[165:164], st_rdata[31:0]};

    reg        emit_pending;

    // Union-Find & Merge 工作寄存器
    reg [7:0]  uf_a, uf_b, uf_cur, uf_root_a, uf_root_b;
    reg [8:0]  uf_hops;
    reg [7:0]  mrg_k, mrg_root;
    reg [ST_W-1:0] mrg_src_buf;
    reg        mrg_rd_phase;
    reg        uf_wait1;

    // 单遍 Top-4 插入表 (v5 P0.1: pick_k 扩至 9-bit 根除 255 标签死循环!)
    reg [8:0]  pick_k;
    reg        pick_d1_v, pick_d2_v;
    reg [7:0]  pick_d1_k, pick_d2_k;
    reg [7:0]  top_lbl  [0:3];
    reg [19:0] top_area [0:3];

    // 共享 56-bit 移位减法除法器 (兼容 Q4/Q6 全幅 720p D96 精确无截断!)
    reg [5:0]  div_cnt;
    reg [55:0] div_rem, div_quot, div_den_r;
    wire [56:0] div_sub = {div_rem[54:0], div_quot[55]} - {1'b0, div_den_r};

    reg [1:0]  calc_slot;
    reg [2:0]  calc_op; // 0:read_stats, 1:avg_x, 2:avg_y, 3:Z(56b), 4:X, 5:Y
    reg        calc_rd_wait;
    reg [ST_W-1:0] calc_st_buf;
    reg [31:0] c_avg_x, c_avg_y, c_z_mm;
    reg        c_x_neg, c_y_neg;

    reg [3:0]  res_valid;
    reg [11:0] res_x0 [0:3], res_y0 [0:3], res_x1 [0:3], res_y1 [0:3];
    reg [19:0] res_ar [0:3];
    reg signed [31:0] res_xm [0:3], res_ym [0:3], res_zm [0:3];
    reg [3:0]  prev_valid;
    reg signed [31:0] prev_xm [0:3], prev_ym [0:3], prev_zm [0:3];

    function signed [31:0] iir_75_25;
        input signed [31:0] p_v;
        input signed [31:0] c_v;
        reg signed [33:0] acc;
        begin
            acc = (p_v <<< 1) + p_v + c_v;
            iir_75_25 = acc >>> 2;
        end
    endfunction

    wire [7:0] s1_up_eff = (s1_y == 12'd0) ? 8'd0 : s1_up_raw;
    wire       can_alloc = (next_new_lbl <= MAX_LBL);

    integer k;
    reg [7:0]  new_lbl_v;
    reg [11:0] nx_x0, nx_y0, nx_x1, nx_y1;
    reg [19:0] nx_ar;
    reg [31:0] nx_sx, nx_sy;
    reg [33:0] nx_sd;
    reg [31:0] dx_abs, dy_abs;
    reg [55:0] wide_num;
    reg [11:0] c_dx_abs, c_dy_abs;
    reg [55:0] c_mul_prod;
    reg signed [31:0] s_val, sm_x, sm_y, sm_z;

    always @(posedge clk) begin
        if (!rst_n) begin
            mst <= M_SCAN; emit_pending <= 1'b0;
            cur_x <= 12'd0; cur_y <= 12'd0;
            row_d_acc <= 32'sd0; pix_d_acc <= 32'sd0;
            row_we <= 1'b0; row_waddr <= 12'd0; row_wdata <= 8'd0;
            s1_v <= 1'b0; s1_sof <= 1'b0; s1_eol <= 1'b0; s1_fg <= 1'b0; s1_frame_end <= 1'b0;
            s1_x <= 12'd0; s1_y <= 12'd0; s1_disp <= 16'd0;
            rf_wr_ptr <= 0; rf_wr_commit <= 0; rf_rd_ptr <= 0;
            rf_we <= 1'b0; rf_waddr <= 0; rf_wdata <= {RUN_W{1'b0}};
            ef_wr_ptr <= 0; ef_wr_commit <= 0; ef_rd_ptr <= 0;
            ef_we <= 1'b0; ef_waddr <= 0; ef_wdata <= 16'd0;
            st_we <= 1'b0; st_waddr <= 8'd0; st_raddr_fsm <= 8'd0; st_wdata <= {ST_W{1'b0}};
            eq_we <= 1'b0; eq_waddr <= 8'd0; eq_raddr <= 8'd0; eq_wdata <= 8'd0;
            lbl_inited <= 256'd0; eq_inited <= 256'd0;
            run_act <= 1'b0; run_lbl <= 8'd0; last_eq_up <= 8'd0;
            run_x0 <= 12'd0; run_x1 <= 12'd0; run_y <= 12'd0;
            run_area <= 12'd0; run_sumx <= 22'd0; run_sumd <= 28'd0;
            next_new_lbl <= 9'd1; max_alloc_lbl <= 8'd0;
            lbl_overflow_r <= 1'b0; rf_overflow_r <= 1'b0; ef_overflow_r <= 1'b0; uf_err_r <= 1'b0;
            fg_pix_cnt_r <= 20'd0;
            c0_v <= 1'b0; c1_v <= 1'b0; c2_v <= 1'b0; c3_v <= 1'b0; c4_v <= 1'b0;
            c_dx_abs <= 12'd0; c_dy_abs <= 12'd0; c_mul_prod <= 56'd0;
            c1_run <= {RUN_W{1'b0}}; c2_run <= {RUN_W{1'b0}};
            c1_sumy <= 24'd0; c2_sumy <= 24'd0;
            c3_lbl <= 8'd0; c4_lbl <= 8'd0;
            c3_wdata <= {ST_W{1'b0}}; c4_wdata <= {ST_W{1'b0}};
            uf_a <= 8'd0; uf_b <= 8'd0; uf_cur <= 8'd0; uf_root_a <= 8'd0; uf_root_b <= 8'd0; uf_hops <= 9'd0;
            mrg_k <= 8'd0; mrg_root <= 8'd0; mrg_src_buf <= {ST_W{1'b0}}; mrg_rd_phase <= 1'b0; uf_wait1 <= 1'b0;
            pick_k <= 9'd1; pick_d1_v <= 1'b0; pick_d2_v <= 1'b0; pick_d1_k <= 8'd0; pick_d2_k <= 8'd0;
            div_cnt <= 6'd0; div_rem <= 56'd0; div_quot <= 56'd0; div_den_r <= 56'd1;
            calc_slot <= 2'd0; calc_op <= 3'd0; calc_rd_wait <= 1'b0; calc_st_buf <= {ST_W{1'b0}};
            c_avg_x <= 32'd0; c_avg_y <= 32'd0; c_z_mm <= 32'd0; c_x_neg <= 1'b0; c_y_neg <= 1'b0;
            out_valid <= 1'b0; out_found <= 1'b0; out_lbl_overflow <= 1'b0;
            out_frame_invalid <= 1'b0; out_err_flags <= 4'd0; out_fg_pix_cnt <= 20'd0;
            out_x0 <= 12'd0; out_y0 <= 12'd0; out_x1 <= 12'd0; out_y1 <= 12'd0;
            out_area <= 20'd0; out_x_mm <= 32'sd0; out_y_mm <= 32'sd0; out_z_mm <= 32'sd0;
            out_obj_valid <= 4'd0; out_obj_x0 <= 48'd0; out_obj_y0 <= 48'd0;
            out_obj_x1 <= 48'd0; out_obj_y1 <= 48'd0; out_obj_area <= 80'd0;
            out_obj_x_mm <= 128'd0; out_obj_y_mm <= 128'd0; out_obj_z_mm <= 128'd0;
            res_valid <= 4'd0; prev_valid <= 4'd0;
            for (k = 0; k < 4; k = k + 1) begin
                top_lbl[k] <= 8'd0; top_area[k] <= 20'd0;
                res_x0[k] <= 12'd0; res_y0[k] <= 12'd0; res_x1[k] <= 12'd0; res_y1[k] <= 12'd0; res_ar[k] <= 20'd0;
                res_xm[k] <= 32'sd0; res_ym[k] <= 32'sd0; res_zm[k] <= 32'sd0;
                prev_xm[k] <= 32'sd0; prev_ym[k] <= 32'sd0; prev_zm[k] <= 32'sd0;
            end
        end else begin
            row_we       <= 1'b0;
            rf_we        <= 1'b0;
            ef_we        <= 1'b0;
            st_we        <= 1'b0;
            eq_we        <= 1'b0;
            out_valid    <= 1'b0;
            rf_wr_commit <= rf_wr_ptr;
            ef_wr_commit <= ef_wr_ptr;

            // =================================================================
            // 4-Stage II=1 Pipelined Run Consumer (M_SCAN / M_DRAIN_RUN)
            //   C0: pop run_fifo -> rf_rdata valid next cycle
            //   C1: latch c1_run & c1_sumy, drive st_raddr_mux = c1_lbl_w
            //   C2: bypass c3/c4/st_rdata, accumulate -> latch c3_wdata
            //   C3: write stats_ram[c3_lbl] <= c3_wdata, shift to c4 for collision fwd
            // =================================================================
            if (run_pipe_mode) begin
                // C0: Pop from run_fifo (1 run/clk!)
                if (!rf_empty) begin
                    rf_rd_ptr <= rf_rd_ptr + 1'b1;
                    c0_v      <= 1'b1;
                end else begin
                    c0_v      <= 1'b0;
                end

                // C1: Capture run + multiply y*area; c1_lbl_w drives stats_ram read port
                c1_v <= c0_v;
                if (c0_v) begin
                    c1_run  <= rf_rdata;
                    c1_sumy <= rf_rdata[73:62] * rf_rdata[61:50];
                end

                // C2: Wait for synchronous stats_ram read (arrives on next posedge)
                c2_v <= c1_v;
                if (c1_v) begin
                    c2_run  <= c1_run;
                    c2_sumy <= c1_sumy;
                end

                // C2->C3: Accumulate with 2-cycle forwarding (c3 & c4)
                c3_v <= c2_v;
                if (c2_v) begin
                    c3_lbl <= c2_lbl;
                    if (!c2_has_prev) begin
                        c3_wdata <= {2'd0, c2_x0, c2_y, c2_x1, c2_y,
                                     {8'd0, c2_area}, {10'd0, c2_sumx}, {8'd0, c2_sumy}, {4'd0, c2_sumd}};
                    end else begin
                        nx_x0 = (c2_x0 < b_x0) ? c2_x0 : b_x0;
                        nx_y0 = (c2_y  < b_y0) ? c2_y  : b_y0;
                        nx_x1 = (c2_x1 > b_x1) ? c2_x1 : b_x1;
                        nx_y1 = (c2_y  > b_y1) ? c2_y  : b_y1;
                        nx_ar = b_area + {8'd0, c2_area};
                        nx_sx = b_sumx + {10'd0, c2_sumx};
                        nx_sy = b_sumy + {8'd0, c2_sumy};
                        nx_sd = b_sumd + {6'd0, c2_sumd};
                        c3_wdata <= {nx_sd[33:32], nx_x0, nx_y0, nx_x1, nx_y1, nx_ar, nx_sx, nx_sy, nx_sd[31:0]};
                    end
                end

                // C3->C4: Commit to stats_ram & retain 1-cycle collision-bypass copy
                c4_v <= c3_v;
                if (c3_v) begin
                    st_we              <= 1'b1;
                    st_waddr           <= c3_lbl;
                    st_wdata           <= c3_wdata;
                    lbl_inited[c3_lbl] <= 1'b1;
                    c4_lbl             <= c3_lbl;
                    c4_wdata           <= c3_wdata;
                end
            end else begin
                c0_v <= 1'b0; c1_v <= 1'b0; c2_v <= 1'b0; c3_v <= 1'b0; c4_v <= 1'b0;
            end

            // =================================================================
            // Main Controller FSM
            // =================================================================
            case (mst)
                M_SCAN: begin
                    s1_v <= in_valid;
                    if (in_valid) begin
                        s1_sof       <= in_sof;
                        s1_eol       <= in_eol || (x_eff == IMG_W - 1);
                        s1_fg        <= is_fg_w;
                        s1_x         <= x_eff;
                        s1_y         <= y_eff;
                        s1_disp      <= in_disp_q4;
                        s1_frame_end <= (x_eff == IMG_W - 1) && (y_eff == IMG_H - 1);

                        if (in_sof) begin
                            row_d_acc <= cfg_plane_c_q16;
                            pix_d_acc <= cfg_plane_c_q16 + {{8{cfg_plane_a_q16[23]}}, cfg_plane_a_q16};
                            cur_x     <= 12'd1;
                            cur_y     <= 12'd0;
                        end else if (x_eff == IMG_W - 1) begin
                            row_d_acc <= row_d_acc + {{8{cfg_plane_b_q16[23]}}, cfg_plane_b_q16};
                            pix_d_acc <= row_d_acc + {{8{cfg_plane_b_q16[23]}}, cfg_plane_b_q16} + {{8{cfg_plane_a_q16[23]}}, cfg_plane_a_q16};
                            cur_x     <= 12'd0;
                            cur_y     <= (y_eff == IMG_H - 1) ? 12'd0 : (y_eff + 12'd1);
                        end else begin
                            pix_d_acc <= cur_plane_q16 + {{8{cfg_plane_a_q16[23]}}, cfg_plane_a_q16};
                            cur_x     <= x_eff + 12'd1;
                            cur_y     <= y_eff;
                        end
                    end

                    if (s1_v) begin
                        if (s1_sof) begin
                            lbl_inited     <= 256'd0;
                            eq_inited      <= 256'd0;
                            rf_wr_ptr      <= 0;
                            rf_wr_commit   <= 0;
                            rf_rd_ptr      <= 0;
                            ef_wr_ptr      <= 0;
                            ef_wr_commit   <= 0;
                            ef_rd_ptr      <= 0;
                            c0_v <= 1'b0; c1_v <= 1'b0; c2_v <= 1'b0; c3_v <= 1'b0; c4_v <= 1'b0;
                            lbl_overflow_r <= 1'b0;
                            rf_overflow_r  <= 1'b0;
                            ef_overflow_r  <= 1'b0;
                            uf_err_r       <= 1'b0;
                            last_eq_up     <= 8'd0;
                            fg_pix_cnt_r   <= s1_fg ? 20'd1 : 20'd0;
                            if (s1_fg) begin
                                row_we        <= 1'b1; row_waddr <= 12'd0; row_wdata <= 8'd1;
                                next_new_lbl  <= 9'd2;
                                max_alloc_lbl <= 8'd1;
                                if (s1_eol) begin
                                    rf_we     <= 1'b1;
                                    rf_waddr  <= 0;
                                    rf_wdata  <= {8'd1, 12'd0, 12'd0, 12'd0, 12'd1, 22'd0, {12'd0, s1_disp}};
                                    rf_wr_ptr <= 1;
                                    run_act   <= 1'b0;
                                end else begin
                                    run_act  <= 1'b1;
                                    run_lbl  <= 8'd1;
                                    run_x0   <= 12'd0; run_x1 <= 12'd0; run_y <= 12'd0;
                                    run_area <= 12'd1; run_sumx <= 22'd0; run_sumd <= {12'd0, s1_disp};
                                end
                            end else begin
                                row_we        <= 1'b1; row_waddr <= 12'd0; row_wdata <= 8'd0;
                                next_new_lbl  <= 9'd1;
                                max_alloc_lbl <= 8'd0;
                                run_act       <= 1'b0;
                            end
                        end else begin
                            if (s1_fg) begin
                                fg_pix_cnt_r <= fg_pix_cnt_r + 20'd1;
                                if (!run_act) begin
                                    if (s1_up_eff != 8'd0) begin
                                        new_lbl_v = s1_up_eff;
                                    end else if (can_alloc) begin
                                        new_lbl_v     = next_new_lbl[7:0];
                                        next_new_lbl  <= next_new_lbl + 9'd1;
                                        max_alloc_lbl <= next_new_lbl[7:0];
                                    end else begin
                                        new_lbl_v      = 8'd0;
                                        lbl_overflow_r <= 1'b1;
                                    end
                                    row_we     <= 1'b1; row_waddr <= s1_x; row_wdata <= new_lbl_v;
                                    last_eq_up <= s1_up_eff;

                                    if (new_lbl_v != 8'd0) begin
                                        if (s1_eol) begin
                                            if (!rf_full) begin
                                                rf_we     <= 1'b1;
                                                rf_waddr  <= rf_wr_ptr[RUN_FIFO_AW-1:0];
                                                rf_wdata  <= {new_lbl_v, s1_x, s1_x, s1_y, 12'd1, {10'd0, s1_x}, {12'd0, s1_disp}};
                                                rf_wr_ptr <= rf_wr_ptr + 1'b1;
                                            end else begin
                                                rf_overflow_r <= 1'b1;
                                            end
                                            run_act <= 1'b0;
                                        end else begin
                                            run_act  <= 1'b1;
                                            run_lbl  <= new_lbl_v;
                                            run_x0   <= s1_x; run_x1 <= s1_x; run_y <= s1_y;
                                            run_area <= 12'd1;
                                            run_sumx <= {10'd0, s1_x};
                                            run_sumd <= {12'd0, s1_disp};
                                        end
                                    end else begin
                                        run_act <= 1'b0;
                                    end
                                end else begin
                                    row_we <= 1'b1; row_waddr <= s1_x; row_wdata <= run_lbl;
                                    if (s1_up_eff != 8'd0 && s1_up_eff != run_lbl && s1_up_eff != last_eq_up) begin
                                        last_eq_up <= s1_up_eff;
                                        if (!ef_full) begin
                                            ef_we     <= 1'b1;
                                            ef_waddr  <= ef_wr_ptr[EQ_FIFO_AW-1:0];
                                            ef_wdata  <= {run_lbl, s1_up_eff};
                                            ef_wr_ptr <= ef_wr_ptr + 1'b1;
                                        end else begin
                                            ef_overflow_r <= 1'b1;
                                        end
                                    end
                                    if (s1_eol) begin
                                        if (!rf_full) begin
                                            rf_we     <= 1'b1;
                                            rf_waddr  <= rf_wr_ptr[RUN_FIFO_AW-1:0];
                                            rf_wdata  <= {run_lbl, run_x0, s1_x, run_y,
                                                          run_area + 12'd1,
                                                          run_sumx + {10'd0, s1_x},
                                                          run_sumd + {12'd0, s1_disp}};
                                            rf_wr_ptr <= rf_wr_ptr + 1'b1;
                                        end else begin
                                            rf_overflow_r <= 1'b1;
                                        end
                                        run_act <= 1'b0;
                                    end else begin
                                        run_x1   <= s1_x;
                                        run_area <= run_area + 12'd1;
                                        run_sumx <= run_sumx + {10'd0, s1_x};
                                        run_sumd <= run_sumd + {12'd0, s1_disp};
                                    end
                                end
                            end else begin
                                row_we     <= 1'b1; row_waddr <= s1_x; row_wdata <= 8'd0;
                                last_eq_up <= 8'd0;
                                if (run_act) begin
                                    if (!rf_full) begin
                                        rf_we     <= 1'b1;
                                        rf_waddr  <= rf_wr_ptr[RUN_FIFO_AW-1:0];
                                        rf_wdata  <= {run_lbl, run_x0, run_x1, run_y, run_area, run_sumx, run_sumd};
                                        rf_wr_ptr <= rf_wr_ptr + 1'b1;
                                    end else begin
                                        rf_overflow_r <= 1'b1;
                                    end
                                    run_act <= 1'b0;
                                end
                            end
                        end

                        if (s1_frame_end) begin
                            mst <= M_DRAIN_RUN;
                        end
                    end
                end

                // 等待 4 级流水消费器与 run_fifo 全部排空落盘!
                M_DRAIN_RUN: begin
                    s1_v <= 1'b0;
                    if (!rf_we && (rf_wr_ptr == rf_rd_ptr) && (rf_wr_commit == rf_wr_ptr) &&
                        !c0_v && !c1_v && !c2_v && !c3_v && !c4_v && !st_we) begin
                        if (frame_invalid_w) begin
                            // 溢出帧快速中止: 严禁发布 found/obj_valid 或污染 IIR 历史!
                            res_valid    <= 4'd0;
                            emit_pending <= 1'b1;
                            mst          <= M_DIV_LD;
                        end else if (!ef_empty) begin
                            mst <= M_EQ_POP;
                        end else if (max_alloc_lbl != 8'd0) begin
                            mrg_k <= max_alloc_lbl;
                            mst   <= M_MRG_FIND;
                        end else begin
                            for (k = 0; k < 4; k = k + 1) begin
                                top_lbl[k]  <= 8'd0;
                                top_area[k] <= 20'd0;
                            end
                            calc_slot    <= 2'd0;
                            calc_op      <= 3'd0;
                            calc_rd_wait <= 1'b0;
                            res_valid    <= 4'd0;
                            emit_pending <= 1'b1;
                            mst          <= M_DIV_LD;
                        end
                    end
                end

                // ---- 精确迭代 Union-Find (带跳数上界与环检测) ----
                M_EQ_POP: begin
                    if (uf_err_r) begin
                        res_valid    <= 4'd0;
                        emit_pending <= 1'b1;
                        mst          <= M_DIV_LD;
                    end else if (!ef_empty) begin
                        ef_rd_ptr <= ef_rd_ptr + 1'b1;
                        mst       <= M_EQ_WAIT;
                    end else begin
                        mrg_k <= max_alloc_lbl;
                        mst   <= M_MRG_FIND;
                    end
                end

                M_EQ_WAIT: begin
                    uf_a     <= ef_rdata[15:8];
                    uf_b     <= ef_rdata[7:0];
                    uf_cur   <= ef_rdata[15:8];
                    uf_hops  <= 9'd0;
                    uf_wait1 <= 1'b0;
                    mst      <= M_FIND_A_REQ;
                end

                M_FIND_A_REQ: begin
                    if (uf_hops >= 9'd255) begin
                        uf_err_r <= 1'b1;
                        mst      <= M_EQ_POP;
                    end else if (!eq_inited[uf_cur]) begin
                        uf_root_a <= uf_cur;
                        uf_cur    <= uf_b;
                        uf_hops   <= 9'd0;
                        uf_wait1  <= 1'b0;
                        mst       <= M_FIND_B_REQ;
                    end else begin
                        eq_raddr <= uf_cur;
                        uf_wait1 <= 1'b1;
                        mst      <= M_FIND_A_WT;
                    end
                end

                M_FIND_A_WT: begin
                    if (uf_wait1) begin
                        uf_wait1 <= 1'b0;
                    end else if (eq_rdata == uf_cur) begin
                        uf_root_a <= uf_cur;
                        uf_cur    <= uf_b;
                        uf_hops   <= 9'd0;
                        mst       <= M_FIND_B_REQ;
                    end else if (eq_rdata > uf_cur) begin
                        // parent 必须严格小于 child (单调无环不变量)
                        uf_err_r <= 1'b1;
                        mst      <= M_EQ_POP;
                    end else begin
                        uf_cur  <= eq_rdata;
                        uf_hops <= uf_hops + 9'd1;
                        mst     <= M_FIND_A_REQ;
                    end
                end

                M_FIND_B_REQ: begin
                    if (uf_hops >= 9'd255) begin
                        uf_err_r <= 1'b1;
                        mst      <= M_EQ_POP;
                    end else if (!eq_inited[uf_cur]) begin
                        uf_root_b <= uf_cur;
                        if (uf_root_a != uf_cur) begin
                            eq_we <= 1'b1;
                            if (uf_root_a < uf_cur) begin
                                eq_waddr <= uf_cur;    eq_wdata <= uf_root_a; eq_inited[uf_cur]    <= 1'b1;
                            end else begin
                                eq_waddr <= uf_root_a; eq_wdata <= uf_cur;    eq_inited[uf_root_a] <= 1'b1;
                            end
                        end
                        mst <= M_EQ_POP;
                    end else begin
                        eq_raddr <= uf_cur;
                        uf_wait1 <= 1'b1;
                        mst      <= M_FIND_B_WT;
                    end
                end

                M_FIND_B_WT: begin
                    if (uf_wait1) begin
                        uf_wait1 <= 1'b0;
                    end else if (eq_rdata == uf_cur) begin
                        uf_root_b <= uf_cur;
                        if (uf_root_a != uf_cur) begin
                            eq_we <= 1'b1;
                            if (uf_root_a < uf_cur) begin
                                eq_waddr <= uf_cur;    eq_wdata <= uf_root_a; eq_inited[uf_cur]    <= 1'b1;
                            end else begin
                                eq_waddr <= uf_root_a; eq_wdata <= uf_cur;    eq_inited[uf_root_a] <= 1'b1;
                            end
                        end
                        mst <= M_EQ_POP;
                    end else if (eq_rdata > uf_cur) begin
                        uf_err_r <= 1'b1;
                        mst      <= M_EQ_POP;
                    end else begin
                        uf_cur  <= eq_rdata;
                        uf_hops <= uf_hops + 9'd1;
                        mst     <= M_FIND_B_REQ;
                    end
                end

                // ---- 将非根标签统计合并至最终根 ----
                M_MRG_FIND: begin
                    if (uf_err_r) begin
                        res_valid    <= 4'd0;
                        emit_pending <= 1'b1;
                        mst          <= M_DIV_LD;
                    end else if (mrg_k == 8'd0) begin
                        for (k = 0; k < 4; k = k + 1) begin
                            top_lbl[k]  <= 8'd0;
                            top_area[k] <= 20'd0;
                        end
                        pick_k    <= 9'd1;
                        pick_d1_v <= 1'b0; pick_d2_v <= 1'b0;
                        pick_d1_k <= 8'd0; pick_d2_k <= 8'd0;
                        mst       <= M_PICK_SCAN;
                    end else if (!lbl_inited[mrg_k] || !eq_inited[mrg_k]) begin
                        mrg_k <= mrg_k - 8'd1;
                    end else begin
                        uf_cur   <= mrg_k;
                        uf_hops  <= 9'd0;
                        eq_raddr <= mrg_k;
                        uf_wait1 <= 1'b1;
                        mst      <= M_MRG_FWT;
                    end
                end

                M_MRG_FWT: begin
                    if (uf_wait1) begin
                        uf_wait1 <= 1'b0;
                    end else if (uf_hops >= 9'd255 || eq_rdata > uf_cur) begin
                        uf_err_r <= 1'b1;
                        mst      <= M_MRG_FIND;
                    end else if (eq_rdata == uf_cur || !eq_inited[eq_rdata]) begin
                        mrg_root <= eq_rdata;
                        if (eq_rdata == mrg_k) begin
                            mrg_k <= mrg_k - 8'd1;
                            mst   <= M_MRG_FIND;
                        end else begin
                            st_raddr_fsm <= mrg_k;
                            mrg_rd_phase <= 1'b1;
                            mst          <= M_MRG_RD_SRC;
                        end
                    end else begin
                        uf_cur   <= eq_rdata;
                        uf_hops  <= uf_hops + 9'd1;
                        eq_raddr <= eq_rdata;
                        uf_wait1 <= 1'b1;
                    end
                end

                M_MRG_RD_SRC: begin
                    if (mrg_rd_phase) begin
                        mrg_rd_phase <= 1'b0;
                    end else begin
                        mrg_src_buf  <= st_rdata;
                        st_raddr_fsm <= mrg_root;
                        mrg_rd_phase <= 1'b1;
                        mst          <= M_MRG_RD_DST;
                    end
                end

                M_MRG_RD_DST: begin
                    if (mrg_rd_phase) begin
                        mrg_rd_phase <= 1'b0;
                    end else begin
                        mst <= M_MRG_WR_DST;
                    end
                end

                M_MRG_WR_DST: begin
                    if (!lbl_inited[mrg_root]) begin
                        st_we    <= 1'b1;
                        st_waddr <= mrg_root;
                        st_wdata <= mrg_src_buf;
                        lbl_inited[mrg_root] <= 1'b1;
                    end else begin
                        nx_x0 = (mrg_src_buf[163:152] < sr_x0) ? mrg_src_buf[163:152] : sr_x0;
                        nx_y0 = (mrg_src_buf[151:140] < sr_y0) ? mrg_src_buf[151:140] : sr_y0;
                        nx_x1 = (mrg_src_buf[139:128] > sr_x1) ? mrg_src_buf[139:128] : sr_x1;
                        nx_y1 = (mrg_src_buf[127:116] > sr_y1) ? mrg_src_buf[127:116] : sr_y1;
                        nx_ar = sr_area + mrg_src_buf[115:96];
                        nx_sx = sr_sumx + mrg_src_buf[95:64];
                        nx_sy = sr_sumy + mrg_src_buf[63:32];
                        nx_sd = sr_sumd + {mrg_src_buf[165:164], mrg_src_buf[31:0]};
                        st_we    <= 1'b1;
                        st_waddr <= mrg_root;
                        st_wdata <= {nx_sd[33:32], nx_x0, nx_y0, nx_x1, nx_y1, nx_ar, nx_sx, nx_sy, nx_sd[31:0]};
                    end
                    lbl_inited[mrg_k] <= 1'b0;
                    mrg_k <= mrg_k - 8'd1;
                    mst   <= M_MRG_FIND;
                end

                // ---- 单遍 2 拍同步 BRAM 流水扫描 1..max_alloc_lbl (9-bit pick_k 零死循环!) ----
                M_PICK_SCAN: begin
                    if (pick_d2_v && lbl_inited[pick_d2_k] && sr_area >= {4'd0, cfg_min_area}) begin
                        if (sr_area > top_area[0]) begin
                            top_area[3] <= top_area[2]; top_lbl[3] <= top_lbl[2];
                            top_area[2] <= top_area[1]; top_lbl[2] <= top_lbl[1];
                            top_area[1] <= top_area[0]; top_lbl[1] <= top_lbl[0];
                            top_area[0] <= sr_area;     top_lbl[0] <= pick_d2_k;
                        end else if (sr_area > top_area[1]) begin
                            top_area[3] <= top_area[2]; top_lbl[3] <= top_lbl[2];
                            top_area[2] <= top_area[1]; top_lbl[2] <= top_lbl[1];
                            top_area[1] <= sr_area;     top_lbl[1] <= pick_d2_k;
                        end else if (sr_area > top_area[2]) begin
                            top_area[3] <= top_area[2]; top_lbl[3] <= top_lbl[2];
                            top_area[2] <= sr_area;     top_lbl[2] <= pick_d2_k;
                        end else if (sr_area > top_area[3]) begin
                            top_area[3] <= sr_area;     top_lbl[3] <= pick_d2_k;
                        end
                    end

                    pick_d2_v <= pick_d1_v;
                    pick_d2_k <= pick_d1_k;

                    if (pick_k <= {1'b0, max_alloc_lbl}) begin
                        st_raddr_fsm <= pick_k[7:0];
                        pick_d1_k    <= pick_k[7:0];
                        pick_d1_v    <= 1'b1;
                        pick_k       <= pick_k + 9'd1;
                    end else if (pick_d1_v || pick_d2_v) begin
                        pick_d1_v <= 1'b0;
                    end else begin
                        calc_slot    <= 2'd0;
                        calc_op      <= 3'd0;
                        calc_rd_wait <= 1'b0;
                        res_valid    <= 4'd0;
                        emit_pending <= 1'b0;
                        mst          <= M_DIV_LD;
                    end
                end

                // ---- 共享 56-bit 除法器顺序解算 Top-4 物理坐标 ----
                M_DIV_LD: begin
                    if (emit_pending) begin
                        out_valid         <= 1'b1;
                        out_lbl_overflow  <= frame_invalid_w;
                        out_frame_invalid <= frame_invalid_w;
                        out_err_flags     <= {uf_err_r, ef_overflow_r, rf_overflow_r, lbl_overflow_r};
                        out_fg_pix_cnt    <= fg_pix_cnt_r;

                        if (frame_invalid_w) begin
                            out_found     <= 1'b0;
                            out_x0        <= 12'd0; out_y0 <= 12'd0; out_x1 <= 12'd0; out_y1 <= 12'd0;
                            out_area      <= 20'd0; out_x_mm <= 32'sd0; out_y_mm <= 32'sd0; out_z_mm <= 32'sd0;
                            out_obj_valid <= 4'd0;
                            out_obj_x0    <= 48'd0; out_obj_y0 <= 48'd0; out_obj_x1 <= 48'd0; out_obj_y1 <= 48'd0;
                            out_obj_area  <= 80'd0;
                            out_obj_x_mm  <= 128'd0; out_obj_y_mm <= 128'd0; out_obj_z_mm <= 128'd0;
                        end else begin
                            out_found     <= res_valid[0];
                            out_x0        <= res_valid[0] ? res_x0[0] : 12'd0;
                            out_y0        <= res_valid[0] ? res_y0[0] : 12'd0;
                            out_x1        <= res_valid[0] ? res_x1[0] : 12'd0;
                            out_y1        <= res_valid[0] ? res_y1[0] : 12'd0;
                            out_area      <= res_valid[0] ? res_ar[0] : 20'd0;
                            out_x_mm      <= res_valid[0] ? res_xm[0] : 32'sd0;
                            out_y_mm      <= res_valid[0] ? res_ym[0] : 32'sd0;
                            out_z_mm      <= res_valid[0] ? res_zm[0] : 32'sd0;
                            out_obj_valid <= res_valid;
                            out_obj_x0    <= {res_x0[3], res_x0[2], res_x0[1], res_x0[0]};
                            out_obj_y0    <= {res_y0[3], res_y0[2], res_y0[1], res_y0[0]};
                            out_obj_x1    <= {res_x1[3], res_x1[2], res_x1[1], res_x1[0]};
                            out_obj_y1    <= {res_y1[3], res_y1[2], res_y1[1], res_y1[0]};
                            out_obj_area  <= {res_ar[3], res_ar[2], res_ar[1], res_ar[0]};
                            out_obj_x_mm  <= {res_xm[3], res_xm[2], res_xm[1], res_xm[0]};
                            out_obj_y_mm  <= {res_ym[3], res_ym[2], res_ym[1], res_ym[0]};
                            out_obj_z_mm  <= {res_zm[3], res_zm[2], res_zm[1], res_zm[0]};
                        end
                        emit_pending <= 1'b0;
                        mst          <= M_SCAN;
                    end else if (top_lbl[calc_slot] == 8'd0 || top_area[calc_slot] == 20'd0) begin
                        res_valid[calc_slot]  <= 1'b0;
                        prev_valid[calc_slot] <= 1'b0;
                        res_x0[calc_slot] <= 12'd0; res_y0[calc_slot] <= 12'd0;
                        res_x1[calc_slot] <= 12'd0; res_y1[calc_slot] <= 12'd0;
                        res_ar[calc_slot] <= 20'd0;
                        res_xm[calc_slot] <= 32'sd0; res_ym[calc_slot] <= 32'sd0; res_zm[calc_slot] <= 32'sd0;
                        if (calc_slot == 2'd3)
                            emit_pending <= 1'b1;
                        else begin
                            calc_slot    <= calc_slot + 2'd1;
                            calc_op      <= 3'd0;
                            calc_rd_wait <= 1'b0;
                        end
                    end else if (calc_op == 3'd0) begin
                        if (!calc_rd_wait) begin
                            st_raddr_fsm <= top_lbl[calc_slot];
                            calc_rd_wait <= 1'b1;
                            uf_wait1     <= 1'b1;
                        end else if (uf_wait1) begin
                            uf_wait1     <= 1'b0;
                        end else begin
                            calc_st_buf  <= st_rdata;
                            calc_rd_wait <= 1'b0;
                            calc_op      <= 3'd1;
                        end
                    end else begin
                        div_rem <= 56'd0;
                        case (calc_op)
                            3'd1: begin // avg_x = sumx / area (32 cycles)
                                div_quot  <= {calc_st_buf[95:64], 24'd0};
                                div_den_r <= {36'd0, calc_st_buf[115:96]};
                                div_cnt   <= 6'd32;
                                mst       <= M_DIV_WT;
                            end
                            3'd2: begin // avg_y = sumy / area (32 cycles)
                                div_quot  <= {calc_st_buf[63:32], 24'd0};
                                div_den_r <= {36'd0, calc_st_buf[115:96]};
                                div_cnt   <= 6'd32;
                                mst       <= M_DIV_WT;
                            end
                            3'd3: begin // Z_mm = (FB_MM_Q4 * area) / sumd (1-cycle mul pipe + 56-cycle div)
                                if (!calc_rd_wait) begin
                                    c_mul_prod   <= {24'd0, FB_MM_Q4[31:0]} * {36'd0, calc_st_buf[115:96]};
                                    calc_rd_wait <= 1'b1;
                                end else begin
                                    calc_rd_wait <= 1'b0;
                                    div_quot     <= c_mul_prod;
                                    div_den_r    <= ({calc_st_buf[165:164], calc_st_buf[31:0]} == 34'd0) ? 56'd1 : {22'd0, calc_st_buf[165:164], calc_st_buf[31:0]};
                                    div_cnt      <= 6'd56;
                                    mst          <= M_DIV_WT;
                                end
                            end
                            3'd4: begin // |X_mm| = |avg_x - CX| * Z / FX (1-cycle 12x20 mul pipe + 32-cycle div)
                                if (!calc_rd_wait) begin
                                    c_mul_prod   <= {24'd0, ({20'd0, c_dx_abs} * {12'd0, c_z_mm[19:0]})};
                                    calc_rd_wait <= 1'b1;
                                end else begin
                                    calc_rd_wait <= 1'b0;
                                    div_quot     <= {c_mul_prod[31:0], 24'd0};
                                    div_den_r    <= {24'd0, FX_INT[31:0]};
                                    div_cnt      <= 6'd32;
                                    mst          <= M_DIV_WT;
                                end
                            end
                            3'd5: begin // |Y_mm| = |avg_y - CY| * Z / FY (1-cycle 12x20 mul pipe + 32-cycle div)
                                if (!calc_rd_wait) begin
                                    c_mul_prod   <= {24'd0, ({20'd0, c_dy_abs} * {12'd0, c_z_mm[19:0]})};
                                    calc_rd_wait <= 1'b1;
                                end else begin
                                    calc_rd_wait <= 1'b0;
                                    div_quot     <= {c_mul_prod[31:0], 24'd0};
                                    div_den_r    <= {24'd0, FY_INT[31:0]};
                                    div_cnt      <= 6'd32;
                                    mst          <= M_DIV_WT;
                                end
                            end
                            default: begin
                                div_quot  <= 56'd0;
                                div_den_r <= 56'd1;
                                div_cnt   <= 6'd1;
                                mst       <= M_DIV_WT;
                            end
                        endcase
                    end
                end

                M_DIV_WT: begin
                    if (div_cnt != 6'd0) begin
                        if (!div_sub[56]) begin
                            div_rem  <= div_sub[55:0];
                            div_quot <= {div_quot[54:0], 1'b1};
                        end else begin
                            div_rem  <= {div_rem[54:0], div_quot[55]};
                            div_quot <= {div_quot[54:0], 1'b0};
                        end
                        div_cnt <= div_cnt - 6'd1;
                    end else begin
                        case (calc_op)
                            3'd1: begin
                                c_avg_x <= div_quot[31:0];
                                if (div_quot[11:0] >= CX_INT[11:0]) begin
                                    c_x_neg  <= 1'b0;
                                    c_dx_abs <= div_quot[11:0] - CX_INT[11:0];
                                end else begin
                                    c_x_neg  <= 1'b1;
                                    c_dx_abs <= CX_INT[11:0] - div_quot[11:0];
                                end
                                calc_op <= 3'd2; mst <= M_DIV_LD;
                            end
                            3'd2: begin
                                c_avg_y <= div_quot[31:0];
                                if (div_quot[11:0] >= CY_INT[11:0]) begin
                                    c_y_neg  <= 1'b0;
                                    c_dy_abs <= div_quot[11:0] - CY_INT[11:0];
                                end else begin
                                    c_y_neg  <= 1'b1;
                                    c_dy_abs <= CY_INT[11:0] - div_quot[11:0];
                                end
                                calc_op <= 3'd3; mst <= M_DIV_LD;
                            end
                            3'd3: begin c_z_mm  <= div_quot[31:0]; calc_op <= 3'd4; mst <= M_DIV_LD; end
                            3'd4: begin
                                s_val = c_x_neg ? -$signed(div_quot[31:0]) : $signed(div_quot[31:0]);
                                res_xm[calc_slot] <= s_val;
                                calc_op <= 3'd5;
                                mst     <= M_DIV_LD;
                            end
                            3'd5: begin
                                s_val = c_y_neg ? -$signed(div_quot[31:0]) : $signed(div_quot[31:0]);
                                sm_x = (cfg_iir_en && prev_valid[calc_slot]) ? iir_75_25(prev_xm[calc_slot], res_xm[calc_slot]) : res_xm[calc_slot];
                                sm_y = (cfg_iir_en && prev_valid[calc_slot]) ? iir_75_25(prev_ym[calc_slot], s_val)             : s_val;
                                sm_z = (cfg_iir_en && prev_valid[calc_slot]) ? iir_75_25(prev_zm[calc_slot], $signed(c_z_mm))   : $signed(c_z_mm);

                                res_valid[calc_slot]  <= 1'b1;
                                res_x0[calc_slot]     <= calc_st_buf[163:152];
                                res_y0[calc_slot]     <= calc_st_buf[151:140];
                                res_x1[calc_slot]     <= calc_st_buf[139:128];
                                res_y1[calc_slot]     <= calc_st_buf[127:116];
                                res_ar[calc_slot]     <= calc_st_buf[115:96];
                                res_xm[calc_slot]     <= sm_x;
                                res_ym[calc_slot]     <= sm_y;
                                res_zm[calc_slot]     <= sm_z;
                                prev_valid[calc_slot] <= 1'b1;
                                prev_xm[calc_slot]    <= sm_x;
                                prev_ym[calc_slot]    <= sm_y;
                                prev_zm[calc_slot]    <= sm_z;

                                if (calc_slot == 2'd3) begin
                                    emit_pending <= 1'b1;
                                    mst          <= M_DIV_LD;
                                end else begin
                                    calc_slot    <= calc_slot + 2'd1;
                                    calc_op      <= 3'd0;
                                    calc_rd_wait <= 1'b0;
                                    mst          <= M_DIV_LD;
                                end
                            end
                            default: mst <= M_SCAN;
                        endcase
                    end
                end

                default: mst <= M_SCAN;
            endcase
        end
    end
endmodule
