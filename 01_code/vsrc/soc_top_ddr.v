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
    output wire        cam2_reset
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
    wire vis_block = (dbus_req_addr[31:7] == 25'h2000C0);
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
    wire [18:0] vis_store_addr;
    wire [7:0]  vis_store_data;
    wire        vis_mem_re;

    stereo_front u_front (
        .clk(clk_sys), .rst(rst),
        .cam1_pclk(cam1_pclk), .cam1_vsync(cam1_vsync),
        .cam1_href(cam1_href), .cam1_data(cam1_data),
        .cam2_pclk(cam2_pclk), .cam2_vsync(cam2_vsync),
        .cam2_href(cam2_href), .cam2_data(cam2_data),
        .store_re(vis_mem_re),
        .store_raddr(vis_store_addr),
        .store_rdata(vis_store_data),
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
        .req_addr(dbus_req_addr[6:2]),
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
        .mem_raddr(vis_store_addr),
        .mem_re(vis_mem_re),
        .mem_rdata(vis_store_data)
    );

    // ------------------------------------------------------------------
    // DDR3 memory window (0x1000_7000).  The AXI master is brought out so
    // that the vendor controller (or the behavioural model in simulation)
    // can be attached without touching anything else.
    // ------------------------------------------------------------------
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

    ddr3_ctrl u_ddr3 (
        .clk(clk_sys), .rst(rst),
        .req_valid(dbus_fire && d_is_ddr),
        .req_we(dbus_req_we),
        .req_addr(dbus_req_addr[4:2]),
        .req_wdata(dbus_req_wdata),
        .rsp_rdata(ddr_rdata),
        .axi_awaddr(ddr_awaddr), .axi_awvalid(ddr_awvalid), .axi_awready(ddr_awready),
        .axi_wdata(ddr_wdata), .axi_wstrb(ddr_wstrb), .axi_wready(ddr_wready),
        .axi_araddr(ddr_araddr), .axi_arvalid(ddr_arvalid), .axi_arready(ddr_arready),
        .axi_rdata(ddr_rdata256), .axi_rvalid(ddr_rvalid),
        .ddr_init_done(ddr_init_done)
    );

`ifdef SIM_VERILATOR
    ddr3_axi_model #(.AW(20)) u_ddrmem (
        .clk(clk_sys), .rst(rst),
        .axi_awaddr(ddr_awaddr), .axi_awvalid(ddr_awvalid), .axi_awready(ddr_awready),
        .axi_wdata(ddr_wdata), .axi_wstrb(ddr_wstrb), .axi_wready(ddr_wready),
        .axi_araddr(ddr_araddr), .axi_arvalid(ddr_arvalid), .axi_arready(ddr_arready),
        .axi_rdata(ddr_rdata256), .axi_rvalid(ddr_rvalid),
        .init_done(ddr_init_done)
    );
`else
    // real Pango DDR3 controller: wired in the next step (pins + fdc)
    assign ddr_awready   = 1'b0;
    assign ddr_wready    = 1'b0;
    assign ddr_arready   = 1'b0;
    assign ddr_rvalid    = 1'b0;
    assign ddr_rdata256  = 256'd0;
    assign ddr_init_done = 1'b0;
`endif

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
