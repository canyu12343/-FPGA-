`ifndef SCPU_SOC_TOP_V
`define SCPU_SOC_TOP_V
`include "vsrc/uart.v"
`include "vsrc/gpio.v"

// Synthesizable SoC: RV32I core + IMEM (32KB ROM) + DMEM (16KB BRAM)
// + UART (115200) + GPIO (8 LEDs + 1 key) + hardware cycle counter.
module soc_top (
    input  wire        clk,
    input  wire        rstn,          // active-low reset
    output wire        uart_tx,
    input  wire        uart_rx,
    output wire [7:0]  led,
    input  wire        key,
    inout  wire [2:0]  i2c_scl,       // open drain SCL, bus 0/1/2
    inout  wire [2:0]  i2c_sda,        // open drain SDA, bus 0/1/2
    // camera 1 DVP (OV5640, MES-FMC-LPC-IO J2)
    input  wire        cam1_pclk,
    input  wire        cam1_vsync,
    input  wire        cam1_href,
    input  wire [7:0]  cam1_data,
    output wire        cam1_reset,
    // camera 2 DVP (OV5640, MES-FMC-LPC-IO J2)
    input  wire        cam2_pclk,
    input  wire        cam2_vsync,
    input  wire        cam2_href,
    input  wire [7:0]  cam2_data,
    output wire        cam2_reset,
    output wire        mem_cs_n,
    output wire        mem_rst_n,
    output wire        mem_ck,
    output wire        mem_ck_n,
    output wire        mem_cke,
    output wire        mem_ras_n,
    output wire        mem_cas_n,
    output wire        mem_we_n,
    output wire        mem_odt,
    output wire [14:0] mem_a,
    output wire [2:0] mem_ba,
    output wire [3:0] mem_dm,
    inout  wire [3:0]  mem_dqs,
    inout  wire [3:0]  mem_dqs_n,
    inout  wire [31:0]  mem_dq,
    input  wire        ref_clk_p,
    input  wire        ref_clk_n
`ifdef SIM_VERILATOR
    , output wire [31:0] pc_debug
    , output wire [31:0] magic
`endif
);
    // 心跳灯：LED[7] 用系统时钟分频闪烁（�?0.7 Hz�?
    wire [7:0] led_cpu;
    reg [25:0] heartbeat;
    always @(posedge clk_sys) heartbeat <= heartbeat + 26'd1;
    assign led = {heartbeat[25], led_cpu[6:0]};

    // 27 MHz -> PLL 45 MHz
    wire clk_sys;
    wire pll_lock;
    pll45 u_pll (
        .clkin1 (clk),
        .clkout0(clk_sys),
        .lock   (pll_lock)
    );

    // Reset synchronizer: assert asynchronously, release synchronously (2 stages),
    // so the internal reset never deasserts near a clock edge (recovery/removal safe).
    reg [1:0] rst_sync;
    always @(posedge clk_sys or negedge rstn) begin
        if (!rstn)
            rst_sync <= 2'b00;
        else
            rst_sync <= {rst_sync[0], 1'b1};
    end
    wire rst = ~rst_sync[1];

    // CPU buses
    wire        ibus_req_valid, ibus_req_ready;
    wire [31:0] ibus_req_addr;
    wire        ibus_rsp_valid, ibus_rsp_ready, ibus_rsp_err;
    wire [31:0] ibus_rsp_rdata;
    wire        ibus1_req_valid, ibus1_req_ready;
    wire [31:0] ibus1_req_addr;
    wire        ibus1_rsp_valid, ibus1_rsp_ready, ibus1_rsp_err;
    wire [31:0] ibus1_rsp_rdata;

    wire        dbus_req_valid, dbus_req_ready, dbus_req_we;
    wire [31:0] dbus_req_addr, dbus_req_wdata;
    wire [3:0]  dbus_req_wstrb;
    wire        dbus_rsp_valid, dbus_rsp_ready, dbus_rsp_err;
    wire [31:0] dbus_rsp_rdata;
    wire        branch_taken;      // branch/jump redirect flag from CPU core

    localparam [3:0] R_NONE=4'd0, R_IMEM=4'd1, R_DMEM=4'd2,
                     R_CNT=4'd3, R_UART=4'd4, R_GPIO=4'd5, R_CLINT=4'd6,
                     R_I2C=4'd7, R_VIS=4'd8, R_DDR=4'd12;

    // ------------------------------------------------------------------
    // Machine timer (CLINT-lite)：mtime / mtimecmp，产�?MTIP 中断
    //   0x2000_2000 mtime   �?32 位（只读�?
    //   0x2000_2004 mtime   �?32 位（只读�?
    //   0x2000_2008 mtimecmp �?32 位（读写�?
    //   0x2000_200C mtimecmp �?32 位（读写�?
    // ------------------------------------------------------------------
    reg [63:0] mtime;
    reg [63:0] mtimecmp;
    reg [31:0] clint_rdata;
    wire timer_irq = (mtime >= mtimecmp);

    // ------------------------------------------------------------------
    // IMEM: 32KB dual-port synchronous ROM (inferred BRAM/ROM)
    // ------------------------------------------------------------------
    reg [31:0] imem [0:8191];
    // The hex image is pre-padded with NOP (0x00000013) to the full 8192-word depth.
    initial begin
        $readmemh("vsrc/imem.hex", imem);
    end
    reg [31:0] imem_ibus_out, imem_ibus1_out, imem_dbus_out;
    always @(posedge clk_sys) begin
        imem_ibus_out  <= imem[ibus_req_addr[14:2]];
        imem_ibus1_out <= imem[ibus1_req_addr[14:2]];
        imem_dbus_out <= imem[dbus_req_addr[14:2]];
    end

    // ------------------------------------------------------------------
    // DMEM: 16KB single-port synchronous BRAM (byte-write capable)
    // ------------------------------------------------------------------
    reg [31:0] dmem [0:4095];
    reg [31:0] dmem_out;
    wire [11:0] dmem_idx = dbus_req_addr[13:2];
    wire dmem_block = (dbus_req_addr[31:28] == 4'b0001) &&
                      (dbus_req_addr[27:14] == 14'b0);
    wire d_is_cnt   = dmem_block && (dbus_req_addr[13:2] == 12'hFFF);
    wire d_is_dmem  = dmem_block && !d_is_cnt;
    wire dbus_fire  = dbus_req_valid && dbus_req_ready;
    wire dmem_we    = dbus_fire && d_is_dmem && dbus_req_we;
    always @(posedge clk_sys) begin
        if (dmem_we) begin
            if (dbus_req_wstrb[0]) dmem[dmem_idx][7:0]   <= dbus_req_wdata[7:0];
            if (dbus_req_wstrb[1]) dmem[dmem_idx][15:8]  <= dbus_req_wdata[15:8];
            if (dbus_req_wstrb[2]) dmem[dmem_idx][23:16] <= dbus_req_wdata[23:16];
            if (dbus_req_wstrb[3]) dmem[dmem_idx][31:24] <= dbus_req_wdata[31:24];
        end else begin
            dmem_out <= dmem[dmem_idx];
        end
    end

    // ------------------------------------------------------------------
    // Hardware cycle counter (free-running, read-only)
    // ------------------------------------------------------------------
    reg [31:0] cycle_count;
    always @(posedge clk_sys) begin
        if (rst) cycle_count <= 32'b0;
        else     cycle_count <= cycle_count + 32'd1;
    end

    // ------------------------------------------------------------------
    // Data address decode
    // ------------------------------------------------------------------
    wire d_is_imem = (dbus_req_addr[31:15] == 17'b0) && !dbus_req_we;

    wire uart_block = (dbus_req_addr[31:8] == 24'h200000);
    wire d_is_uart  = uart_block &&
                      (( dbus_req_we && dbus_req_addr[3:2] == 2'b00) ||
                       (!dbus_req_we && (dbus_req_addr[3:2] == 2'b00 ||
                                         dbus_req_addr[3:2] == 2'b01)));

    wire gpio_block = (dbus_req_addr[31:8] == 24'h200010);
    wire d_is_gpio  = gpio_block &&
                      (( dbus_req_we && dbus_req_addr[3:2] == 2'b00) ||
                       (!dbus_req_we && (dbus_req_addr[3:2] == 2'b00 ||
                                         dbus_req_addr[3:2] == 2'b01)));

    wire clint_block = (dbus_req_addr[31:4] == 28'h2000200);
    wire d_is_clint  = clint_block;

    // I2C / SCCB master: 128 byte window at 0x1000_5000 (8 x 32 bit regs)
    wire i2c_block = (dbus_req_addr[31:7] == 25'h2000A0);
    wire d_is_i2c  = i2c_block;

    // Vision pipeline register window: 128 byte window at 0x1000_6000
    wire vis_block = (dbus_req_addr[31:8] == 24'h100060);
    wire d_is_vis  = vis_block;

    // DDR3 memory window: 256 bytes at 0x1000_7000
    wire ddr_block = (dbus_req_addr[31:8] == 24'h100070);
    wire d_is_ddr  = ddr_block;

    // mtime 自由运行；mtimecmp 复位为全 1（不会误触发中断�?
    always @(posedge clk_sys) begin
        if (rst) begin
            mtime      <= 64'd0;
            mtimecmp   <= 64'hFFFF_FFFF_FFFF_FFFF;
            clint_rdata<= 32'd0;
        end else begin
            mtime <= mtime + 64'd1;
            if (dbus_fire && d_is_clint) begin
                if (dbus_req_we) begin
                    case (dbus_req_addr[3:2])
                      2'b10: mtimecmp[31:0]  <= dbus_req_wdata;
                      2'b11: mtimecmp[63:32] <= dbus_req_wdata;
                      default: ;
                    endcase
                end else begin
                    case (dbus_req_addr[3:2])
                      2'b00: clint_rdata <= mtime[31:0];
                      2'b01: clint_rdata <= mtime[63:32];
                      2'b10: clint_rdata <= mtimecmp[31:0];
                      2'b11: clint_rdata <= mtimecmp[63:32];
                    endcase
                end
            end
        end
    end

    // ------------------------------------------------------------------
    // Bus handshake: request accepted on request cycle, response next cycle
    // ------------------------------------------------------------------
    assign ibus_req_ready  = 1'b1;
    assign ibus1_req_ready = 1'b1;
    assign dbus_req_ready = 1'b1;

    // Instruction response phase; a branch redirect discards the pending fetch.
    reg i_phase;
    always @(posedge clk_sys) begin
        if (rst)
            i_phase <= 1'b0;
        else if (branch_taken)
            i_phase <= 1'b0;
        else if (ibus_req_valid && ibus_req_ready)
            i_phase <= 1'b1;
        else if (i_phase && ibus_rsp_ready)
            i_phase <= 1'b0;
    end
    assign ibus_rsp_valid = i_phase;
    assign ibus_rsp_err   = (ibus_req_addr >= 32'h00008000);
    assign ibus_rsp_rdata = imem_ibus_out;

    // 第二取指通道（双发射用）
    reg i_phase1;
    always @(posedge clk_sys) begin
        if (rst)
            i_phase1 <= 1'b0;
        else if (branch_taken)
            i_phase1 <= 1'b0;
        else if (ibus1_req_valid && ibus1_req_ready)
            i_phase1 <= 1'b1;
        else if (i_phase1 && ibus1_rsp_ready)
            i_phase1 <= 1'b0;
    end
    assign ibus1_rsp_valid = i_phase1;
    assign ibus1_rsp_err   = (ibus1_req_addr >= 32'h00008000);
    assign ibus1_rsp_rdata = imem_ibus1_out;

    // Data response phase and the captured source selector
    reg d_phase;
    reg [3:0] rsel;
    always @(posedge clk_sys) begin
        if (rst) begin
            d_phase <= 1'b0;
            rsel    <= R_NONE;
        end else if (dbus_req_valid && dbus_req_ready) begin
            d_phase <= 1'b1;
            if (d_is_imem)        rsel <= R_IMEM;
            else if (d_is_dmem)   rsel <= R_DMEM;
            else if (d_is_cnt)    rsel <= R_CNT;
            else if (d_is_uart)   rsel <= R_UART;
            else if (d_is_gpio)   rsel <= R_GPIO;
            else if (d_is_clint)  rsel <= R_CLINT;
            else if (d_is_i2c)    rsel <= R_I2C;
            else if (d_is_vis)    rsel <= R_VIS;
            else if (d_is_ddr)    rsel <= R_DDR;
            else                  rsel <= R_NONE;
        end else if (d_phase && dbus_rsp_ready) begin
            d_phase <= 1'b0;
        end
    end
    assign dbus_rsp_valid = d_phase;
    assign dbus_rsp_err   = (rsel == R_NONE);

    wire [31:0] uart_rdata, gpio_rdata, i2c_rdata, vis_rdata, ddr_rdata;
    wire [27:0]  ddr_awaddr;
    wire         ddr_awvalid, ddr_awready;
    wire [255:0] ddr_wdata;
    wire [31:0]  ddr_wstrb;
    wire         ddr_wready;
    wire [27:0]  ddr_araddr;
    wire         ddr_arvalid, ddr_arready;
    wire [255:0] ddr_rdata256;
    wire         ddr_rvalid;
    wire         ddr_init_done;

    // Two level read data tree: group 0 = internal memories, group 1 =
    // peripherals, group 2 = vision window.  Keeps the CPU load-data path
    // shorter than the original flat conditional chain.
    wire [31:0] rdata_g0 =
        (rsel == R_IMEM) ? imem_dbus_out :
        (rsel == R_DMEM) ? dmem_out :
        (rsel == R_CNT)  ? cycle_count : 32'b0;
    wire [31:0] rdata_g1 =
        (rsel == R_UART)  ? uart_rdata  :
        (rsel == R_GPIO)  ? gpio_rdata  :
        (rsel == R_CLINT) ? clint_rdata :
                            i2c_rdata;
    wire [31:0] rdata_g2 =
        (rsel == R_VIS) ? vis_rdata : 32'b0;
    wire [31:0] rdata_g3 =
        (rsel == R_DDR) ? ddr_rdata : 32'b0;

    assign dbus_rsp_rdata =
        (rsel[3:2] == 2'd0) ? rdata_g0 :
        (rsel[3:2] == 2'd1) ? rdata_g1 :
        (rsel[3:2] == 2'd2) ? rdata_g2 : rdata_g3;

    // ------------------------------------------------------------------
    // Peripherals
    // ------------------------------------------------------------------
    uart #(.CLK_FREQ(111480000)) u_uart (
        .clk(clk_sys), .rst(rst),
        .req_valid(dbus_fire && d_is_uart),
        .req_we(dbus_req_we),
        .req_addr(dbus_req_addr[3:0]),
        .req_wdata(dbus_req_wdata),
        .rsp_rdata(uart_rdata),
        .tx(uart_tx), .rx(uart_rx)
    );

    gpio u_gpio (
        .clk(clk_sys), .rst(rst),
        .req_valid(dbus_fire && d_is_gpio),
        .req_we(dbus_req_we),
        .req_addr(dbus_req_addr[3:0]),
        .req_wdata(dbus_req_wdata),
        .rsp_rdata(gpio_rdata),
        .led(led_cpu), .key(key)
    );

    // ------------------------------------------------------------------
    // I2C / SCCB master (0x1000_5000), one engine, three bus ports
    //   bus 0 : on board HDMI TX chip   (hd_scl / hd_sda)
    //   bus 1 : stereo camera 1 SCCB    (cmos1_scl / cmos1_sda)
    //   bus 2 : stereo camera 2 SCCB    (cmos2_scl / cmos2_sda)
    // ------------------------------------------------------------------
    i2c_master #(.CLK_FREQ(111480000)) u_i2c (
        .clk(clk_sys), .rst(rst),
        .req_valid(dbus_fire && d_is_i2c),
        .req_we(dbus_req_we),
        .req_addr(dbus_req_addr[6:2]),
        .req_wdata(dbus_req_wdata),
        .rsp_rdata(i2c_rdata),
        .scl(i2c_scl),
        .sda(i2c_sda)
    );

    // ------------------------------------------------------------------
    // Vision pipeline register window (0x1000_6000).
    // The pipeline side is tied off until the stereo pipeline is added;
    // st_present = 0 tells software that no pipeline is instantiated yet.
    // ------------------------------------------------------------------
    wire [7:0]  vis_disp_range;
    wire [3:0]  vis_win_size;
    wire [15:0] vis_thresh;
    wire [15:0] vis_roi_x0, vis_roi_y0, vis_roi_x1, vis_roi_y1;
    wire [15:0] vis_img_w, vis_img_h;
    wire        vis_cont, vis_mode, vis_start, vis_reset;

    // ------------------------------------------------------------------
    // Stereo DVP capture front end (two OV5640 receivers, one per pclk
    // domain) and the camera power-on reset (~9.4 ms at 111.48 MHz).
    // ------------------------------------------------------------------
    reg [19:0] cam_por;
    always @(posedge clk_sys) begin
        if (rst) cam_por <= 20'd0;
        else if (!cam_por[19]) cam_por <= cam_por + 20'd1;
    end
    assign cam1_reset = cam_por[19];
    assign cam2_reset = cam_por[19];

    wire [31:0] vis_frame_cnt, vis_pix_cnt, vis_frame_cnt2, vis_sync_err;
    wire [15:0] vis_line_cnt;
    wire        vis_busy, vis_done, vis_present, vis_overflow;
    wire [31:0] vis_frame_sum, vis_grab_bytes;

    wire        vis_beat_wen;
    wire [271:0] vis_beat_wdata;
    wire        vis_beat_full;
    wire        vis_beat2_wen;
    wire [271:0] vis_beat2_wdata;
    wire        vis_beat2_full;
    stereo_front u_front (
        .clk(clk_sys), .rst(rst),
        .cam1_pclk(cam1_pclk), .cam1_vsync(cam1_vsync),
        .cam1_href(cam1_href), .cam1_data(cam1_data),
        .cam2_pclk(cam2_pclk), .cam2_vsync(cam2_vsync),
        .cam2_href(cam2_href), .cam2_data(cam2_data),
        .beat_wen(vis_beat_wen),
        .beat_wdata(vis_beat_wdata),
        .beat_full(vis_beat_full),
        .rst_cam1(rst_cam1),
        .rst_cam2(rst_cam2),
        .beat2_wen(vis_beat2_wen),
        .beat2_wdata(vis_beat2_wdata),
        .beat2_full(vis_beat2_full),
        .st_frame_cnt(vis_frame_cnt),
        .st_line_cnt(vis_line_cnt),
        .st_pix_cnt(vis_pix_cnt),
        .st_busy(vis_busy),
        .st_done(vis_done),
        .st_present(vis_present),
        .st_overflow(vis_overflow),
        .st_frame_cnt2(vis_frame_cnt2),
        .st_sync_err(vis_sync_err),
        .st_frame_sum(vis_frame_sum),
        .st_grab_bytes(vis_grab_bytes)
    );
    vis_regs u_vis (
        .clk(clk_sys), .rst(rst),
        .req_valid(dbus_fire && d_is_vis),
        .req_we(dbus_req_we),
        .req_addr(dbus_req_addr[7:2]),
        .req_wdata(dbus_req_wdata),
        .rsp_rdata(vis_rdata),
        .cfg_disp_range(vis_disp_range),
        .cfg_win_size(vis_win_size),
        .cfg_thresh(vis_thresh),
        .cfg_roi_x0(vis_roi_x0),
        .cfg_roi_y0(vis_roi_y0),
        .cfg_roi_x1(vis_roi_x1),
        .cfg_roi_y1(vis_roi_y1),
        .cfg_img_w(vis_img_w),
        .cfg_img_h(vis_img_h),
        .cfg_cont(vis_cont),
        .cfg_mode(vis_mode),
        .start_pulse(vis_start),
        .reset_pulse(vis_reset),
        .st_present(vis_present),
        .st_busy(vis_busy),
        .st_done(vis_done),
        .st_overflow(vis_overflow),
        .st_frame_cnt(vis_frame_cnt),
        .st_disp0(10'd0),
        .st_depth0(32'd0),
        .st_invalid_cnt(32'd0),
        .st_pix_cnt(vis_pix_cnt),
        .st_line_cnt(vis_line_cnt),
        .st_frame_cnt2(vis_frame_cnt2),
        .st_sync_err(vis_sync_err),
        .st_frame_sum(vis_frame_sum),
        .st_grab_bytes(vis_grab_bytes),
        .st_frm_beats(ddr_frm_beats),
        .lb_row(lb_row), .lb_col(lb_col), .lb_data(lb_data),
        .row_addr(row_addr), .row_sel(row_sel), .row_go(row_go),
        .row_busy(row_busy), .row_done(row_done),
        .m_go_tog(m_go_tog), .m_busy(m_busy), .m_done_tog(m_done_tog),
        .m_lbase(m_lbase), .m_rbase(m_rbase), .m_dbase(m_dbase)
    );

    // ------------------------------------------------------------------
    // DDR3 frame memory
    //   clk_sys    : register window + toggle handshake
    //   core clock : one AXI master shared by the CPU and the frame
    //                capture stream (CPU wins)
    // ------------------------------------------------------------------
    wire        ddr_cmd_req, ddr_cmd_ack, ddr_cmd_we;
    wire [27:0] ddr_cmd_addr;
    wire [31:0] ddr_cmd_wdata, ddr_cmd_rdata;
    wire        core_clk;
    wire        vis_beat_ren, vis_beat2_ren;
    wire        vis_beat_empty, vis_beat2_empty;
    wire [271:0] vis_beat_rdata, vis_beat2_rdata;
    wire [31:0] ddr_frm_beats;

    cdc_fifo #(.DW(272), .AW(4)) u_beat_fifo (
        .wclk(cam1_pclk), .wrst(rst_cam1),
        .wen(vis_beat_wen), .wdata(vis_beat_wdata), .wfull(vis_beat_full),
        .rclk(core_clk), .rrst(rst),
        .ren(vis_beat_ren), .rdata(vis_beat_rdata), .rempty(vis_beat_empty)
    );

    cdc_fifo #(.DW(272), .AW(4)) u_beat_fifo2 (
        .wclk(cam2_pclk), .wrst(rst_cam2),
        .wen(vis_beat2_wen), .wdata(vis_beat2_wdata), .wfull(vis_beat2_full),
        .rclk(core_clk), .rrst(rst),
        .ren(vis_beat2_ren), .rdata(vis_beat2_rdata), .rempty(vis_beat2_empty)
    );

    ddr3_ctrl u_ddr3 (
        .clk(clk_sys), .rst(rst),
        .req_valid(dbus_fire && d_is_ddr),
        .req_we(dbus_req_we),
        .req_addr(dbus_req_addr[4:2]),
        .req_wdata(dbus_req_wdata),
        .rsp_rdata(ddr_rdata),
        .cmd_req(ddr_cmd_req), .cmd_we(ddr_cmd_we),
        .cmd_addr(ddr_cmd_addr), .cmd_wdata(ddr_cmd_wdata),
        .cmd_ack(ddr_cmd_ack), .cmd_rdata(ddr_cmd_rdata),
        .ddr_init_done(ddr_init_done)
    );

`ifdef SIM_VERILATOR
    assign core_clk = clk_sys;      // the model runs on the system clock
`endif

    ddr3_core u_ddr3_core (
        .clk(core_clk), .rst(rst),
        .cmd_req(ddr_cmd_req), .cmd_we(ddr_cmd_we),
        .cmd_addr(ddr_cmd_addr), .cmd_wdata(ddr_cmd_wdata),
        .cmd_ack(ddr_cmd_ack), .cmd_rdata(ddr_cmd_rdata),
        .frm1_valid(!vis_beat_empty),  .frm1_data(vis_beat_rdata),  .frm1_ready(vis_beat_ren),
        .frm2_valid(!vis_beat2_empty), .frm2_data(vis_beat2_rdata), .frm2_ready(vis_beat2_ren),
        .frm_beats(ddr_frm_beats),
        .ln_req(ln_req_mux), .ln_addr(ln_addr_mux), .ln_ack(ln_ack_mux),
        .ln_data(rf_rd_data), .ln_valid(ln_valid_mux),
        .frm3_valid(eng_f3_valid), .frm3_data(eng_f3_data), .frm3_ready(eng_f3_ready), .f3_busy(eng_f3_busy),
        .axi_awaddr(ddr_awaddr), .axi_awvalid(ddr_awvalid), .axi_awready(ddr_awready),
        .axi_wdata(ddr_wdata), .axi_wstrb(ddr_wstrb), .axi_wready(ddr_wready),
        .axi_araddr(ddr_araddr), .axi_arvalid(ddr_arvalid), .axi_arready(ddr_arready),
        .axi_rdata(ddr_rdata256), .axi_rvalid(ddr_rvalid)
    );

`ifdef SIM_VERILATOR
    // device pins idle in simulation
    assign mem_cs_n = 1'b1;   assign mem_rst_n = 1'b1;
    assign mem_ck   = 1'b0;   assign mem_ck_n  = 1'b1;
    assign mem_cke  = 1'b0;   assign mem_ras_n = 1'b1;
    assign mem_cas_n= 1'b1;   assign mem_we_n  = 1'b1;
    assign mem_odt  = 1'b0;
    assign mem_a    = 15'd0;  assign mem_ba    = 3'd0;
    assign mem_dm   = 4'd0;

    ddr3_axi_model #(.AW(23)) u_ddrmem (
        .clk(core_clk), .rst(rst),
        .axi_awaddr(ddr_awaddr), .axi_awvalid(ddr_awvalid), .axi_awready(ddr_awready),
        .axi_wdata(ddr_wdata), .axi_wstrb(ddr_wstrb), .axi_wready(ddr_wready),
        .axi_araddr(ddr_araddr), .axi_arvalid(ddr_arvalid), .axi_arready(ddr_arready),
        .axi_rdata(ddr_rdata256), .axi_rvalid(ddr_rvalid),
        .init_done(ddr_init_done)
    );
`else
    // ---------------- real Pango DDR3 controller -------------------
    wire ref_clk;
    GTP_INBUFDS u_refclk_buf (
        .O  (ref_clk),
        .I  (ref_clk_p),
        .IB (ref_clk_n)
    );

    wire ddr_awready_w, ddr_wready_w, ddr_arready_w, ddr_rvalid_w;
    wire [3:0] ddr_wusero_id, ddr_rid;
    wire ddr_wusero_last, ddr_rlast;
    wire [255:0] ddr_rdata256_w;
    wire ddr_init_done_w;

    ddr3_test u_ddr3_ip (
        .ref_clk                (ref_clk),
        .resetn                 (~rst),
        .core_clk               (core_clk),
        .pll_lock               (),
        .phy_pll_lock           (),
        .gpll_lock              (),
        .rst_gpll_lock          (),
        .ddrphy_cpd_lock        (),
        .ddr_init_done          (ddr_init_done_w),

        .axi_awaddr             (ddr_awaddr),
        .axi_awuser_ap          (1'b0),
        .axi_awuser_id          (4'd0),
        .axi_awlen              (4'd0),
        .axi_awready            (ddr_awready_w),
        .axi_awvalid            (ddr_awvalid),

        .axi_wdata              (ddr_wdata),
        .axi_wstrb              (ddr_wstrb),
        .axi_wready             (ddr_wready_w),
        .axi_wusero_id          (ddr_wusero_id),
        .axi_wusero_last        (ddr_wusero_last),

        .axi_araddr             (ddr_araddr),
        .axi_aruser_ap          (1'b0),
        .axi_aruser_id          (4'd0),
        .axi_arlen              (4'd0),
        .axi_arready            (ddr_arready_w),
        .axi_arvalid            (ddr_arvalid),

        .axi_rdata              (ddr_rdata256_w),
        .axi_rid                (ddr_rid),
        .axi_rlast              (ddr_rlast),
        .axi_rvalid             (ddr_rvalid_w),

        .apb_clk                (clk_sys),
        .apb_rst_n              (~rst),
        .apb_sel                (1'b0),
        .apb_enable             (1'b0),
        .apb_addr               (8'd0),
        .apb_write              (1'b0),
        .apb_ready              (),
        .apb_wdata              (16'd0),
        .apb_rdata              (),

        .mem_cs_n               (mem_cs_n),
        .mem_rst_n              (mem_rst_n),
        .mem_ck                 (mem_ck),
        .mem_ck_n               (mem_ck_n),
        .mem_cke                (mem_cke),
        .mem_ras_n              (mem_ras_n),
        .mem_cas_n              (mem_cas_n),
        .mem_we_n               (mem_we_n),
        .mem_odt                (mem_odt),
        .mem_a                  (mem_a),
        .mem_ba                 (mem_ba),
        .mem_dqs                (mem_dqs),
        .mem_dqs_n              (mem_dqs_n),
        .mem_dq                 (mem_dq),
        .mem_dm                 (mem_dm),

        .dbg_gate_start         (1'b0),
        .dbg_cpd_start          (1'b0),
        .dbg_ddrphy_rst_n       (1'b1),
        .dbg_gpll_scan_rst      (1'b0),
        .samp_position_dyn_adj  (1'b0),
        .init_samp_position_even(32'd0),
        .init_samp_position_odd (32'd0),
        .wrcal_position_dyn_adj (1'b0),
        .init_wrcal_position    (32'd0),
        .force_read_clk_ctrl    (1'b0),
        .init_slip_step         (16'd0),
        .init_read_clk_ctrl     (12'd0),
        .debug_calib_ctrl       (),
        .dbg_slice_status       (),
        .dbg_slice_state        (),
        .debug_data             (),
        .dbg_dll_upd_state      (),
        .debug_gpll_dps_phase   (),
        .dbg_rst_dps_state      (),
        .dbg_tran_err_rst_cnt   (),
        .dbg_ddrphy_init_fail   (),
        .debug_cpd_offset_adj   (1'b0),
        .debug_cpd_offset_dir   (1'b0),
        .debug_cpd_offset       (10'd0),
        .debug_dps_cnt_dir0     (),
        .debug_dps_cnt_dir1     (),
        .ck_dly_en              (1'b0),
        .init_ck_dly_step       (8'd0),
        .ck_dly_set_bin         (),
        .align_error            (),
        .debug_rst_state        (),
        .debug_cpd_state        ()
    );

    assign ddr_awready   = ddr_awready_w;
    assign ddr_wready    = ddr_wready_w;
    assign ddr_arready   = ddr_arready_w;
    assign ddr_rvalid    = ddr_rvalid_w;
    assign ddr_rdata256  = ddr_rdata256_w;
    assign ddr_init_done = ddr_init_done_w;
`endif

    // ---------------- line buffer + row fetch -----------------------
    wire [2:0]   lb_row;
    wire [9:0]   lb_col;
    wire [7:0]   lb_data;
    wire [27:0]  row_addr;
    wire [2:0]   row_sel;
    wire         row_go, row_busy, row_done;
    wire [55:0]  lb_window;
    wire         rf_we;
    wire [2:0]   rf_wrow;
    wire [9:0]   rf_wcol;
    wire [7:0]   rf_wdata;
    wire         rf_rd_req, rf_rd_ack, rf_rd_valid;
    wire [27:0]  rf_rd_addr;
    wire [255:0] rf_rd_data;
    wire [9:0]   lb_row_len = 10'd640;

    line_buf7 #(.W(1024), .AW(10)) u_lb (
        .clk(core_clk), .rst(rst),
        .we(rf_we), .wrow(rf_wrow), .wcol(rf_wcol), .wdata(rf_wdata),
        .rrow(lb_row), .rcol(lb_col), .rdata(lb_data),
        .wincol(lb_col), .rot(3'd0), .window(lb_window)
    );

    row_fetch #(.W(1024), .AW(10)) u_rowfetch (
        .clk(core_clk), .rst(rst),
        .start(row_go), .base(row_addr), .row_sel(row_sel), .len(lb_row_len),
        .rd_req(rf_rd_req), .rd_addr(rf_rd_addr), .rd_ack(rf_rd_ack),
        .rd_data(rf_rd_data), .rd_valid(rf_rd_valid),
        .we(rf_we), .wrow(rf_wrow), .wcol(rf_wcol), .wdata(rf_wdata),
        .busy(row_busy), .done(row_done)
    );

    // ---------------- Census matcher engine -------------------------
    wire         m_go_tog, m_busy, m_done_tog;
    wire [27:0]  m_lbase, m_rbase, m_dbase;
    wire         eng_ln_req, eng_ln_ack;
    wire [27:0]  eng_ln_addr;
    wire         eng_f3_valid, eng_f3_ready, eng_f3_busy;
    wire [271:0] eng_f3_data;
    wire         ln_sel = m_busy;          // engine owns the read port while running
    wire         ln_req_mux  = ln_sel ? eng_ln_req  : rf_rd_req;
    wire [27:0]  ln_addr_mux = ln_sel ? eng_ln_addr : rf_rd_addr;
    wire         ln_ack_mux;
    wire         ln_valid_mux;
    assign rf_rd_ack   = ln_ack_mux   && !ln_sel;
    assign eng_ln_ack  = ln_ack_mux   &&  ln_sel;
    assign rf_rd_valid = ln_valid_mux && !ln_sel;

    match_engine u_match_eng (
        .clk(core_clk), .rst(rst),
        .go_tog(m_go_tog),
        .img_w(vis_img_w[9:0]), .img_h(vis_img_h[9:0]),
        .left_base(m_lbase), .right_base(m_rbase),
        .disp_base(m_dbase),
        .busy(m_busy), .done_tog(m_done_tog),
        .ln_req(eng_ln_req), .ln_addr(eng_ln_addr), .ln_ack(eng_ln_ack),
        .ln_data(rf_rd_data), .ln_valid(ln_valid_mux && ln_sel),
        .f3_valid(eng_f3_valid), .f3_data(eng_f3_data), .f3_ready(eng_f3_ready),
        .f3_busy(eng_f3_busy)
    );

    cpu_core u_cpu (
        .clk(clk_sys), .rst(rst),
        .ibus_req_valid(ibus_req_valid), .ibus_req_ready(ibus_req_ready), .ibus_req_addr(ibus_req_addr),
        .ibus_rsp_valid(ibus_rsp_valid), .ibus_rsp_ready(ibus_rsp_ready), .ibus_rsp_rdata(ibus_rsp_rdata), .ibus_rsp_err(ibus_rsp_err),
        .ibus1_req_valid(ibus1_req_valid), .ibus1_req_ready(ibus1_req_ready), .ibus1_req_addr(ibus1_req_addr),
        .ibus1_rsp_valid(ibus1_rsp_valid), .ibus1_rsp_ready(ibus1_rsp_ready), .ibus1_rsp_rdata(ibus1_rsp_rdata), .ibus1_rsp_err(ibus1_rsp_err),
        .dbus_req_valid(dbus_req_valid), .dbus_req_ready(dbus_req_ready), .dbus_req_addr(dbus_req_addr),
        .dbus_req_we(dbus_req_we), .dbus_req_wdata(dbus_req_wdata), .dbus_req_wstrb(dbus_req_wstrb),
        .dbus_rsp_valid(dbus_rsp_valid), .dbus_rsp_ready(dbus_rsp_ready), .dbus_rsp_rdata(dbus_rsp_rdata), .dbus_rsp_err(dbus_rsp_err),
        .timer_irq(timer_irq),
        .branch_taken(branch_taken)
    );

`ifdef SIM_VERILATOR
    assign pc_debug = u_cpu.pc;
    assign magic    = dmem[0];
`endif
endmodule
`endif
