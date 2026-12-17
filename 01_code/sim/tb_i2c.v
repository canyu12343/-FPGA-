//=============================================================================
// tb_i2c.v -- Verilator testbench for the I2C / SCCB master
//-----------------------------------------------------------------------------
//  Same debug port set as tb_dv.v so that csrc/main_dv.cpp can drive it.
//  Instantiates soc_top plus four behavioural I2C slaves and six pull-ups that
//  model the real bus:
//     bus 0 : 0x2B (HDMI TX style, 2 byte sub address) + 0x50 (EEPROM, 1 byte)
//     bus 1 : 0x3C (camera 1 SCCB, 2 byte sub address)
//     bus 2 : 0x3C (camera 2 SCCB, 2 byte sub address, different content)
//=============================================================================
`include "vsrc/soc_top.v"

module tb_top (
    input  wire        clk,
    input  wire        rstn,
    output wire        uart_tx,
    output wire [7:0]  led
`ifdef SIM_VERILATOR
    , output wire [31:0] pc_debug
    , output wire [31:0] magic
    , output wire [31:0] p_cyc
    , output wire [31:0] p_iss
    , output wire [31:0] p_redir
    , output wire [31:0] p_memstall
    , output wire [31:0] p_ldstall
    , output wire [31:0] p_dual
`endif
);
    reg key, uart_rx;
    initial begin key = 1'b1; uart_rx = 1'b1; end

    // ------------------------------------------------------------------
    // I2C pads: one net per wire, pull-ups model the board resistors
    // ------------------------------------------------------------------
    wire scl0, sda0, scl1, sda1, scl2, sda2;
    pullup (scl0); pullup (sda0);
    pullup (scl1); pullup (sda1);
    pullup (scl2); pullup (sda2);

    // ------------------------------------------------------------------
    // camera DVP nets: driven by the behavioural sensors when CAM_MODEL is
    // defined (vision window test), tied idle otherwise (I2C test)
    // ------------------------------------------------------------------
    wire        cam1_pclk, cam1_vsync, cam1_href;
    wire [7:0]  cam1_data;
    wire        cam2_pclk, cam2_vsync, cam2_href;
    wire [7:0]  cam2_data;
    wire        cam1_reset, cam2_reset;

`ifdef CAM_MODEL
    dvp_cam_model #(.W(64), .H(32), .HBLANK(8), .VBLANK(4), .SEED(8'h00)) u_dvp1 (
        .clk(clk), .rst(~rstn),
        .pclk(cam1_pclk), .vsync(cam1_vsync), .href(cam1_href), .data(cam1_data));

    dvp_cam_model #(.W(64), .H(32), .HBLANK(8), .VBLANK(4), .SEED(8'h40)) u_dvp2 (
        .clk(clk), .rst(~rstn),
        .pclk(cam2_pclk), .vsync(cam2_vsync), .href(cam2_href), .data(cam2_data));
`else
    assign cam1_pclk = 1'b0;  assign cam1_vsync = 1'b1;
    assign cam1_href = 1'b0;  assign cam1_data = 8'd0;
    assign cam2_pclk = 1'b0;  assign cam2_vsync = 1'b1;
    assign cam2_href = 1'b0;  assign cam2_data = 8'd0;
`endif

    soc_top dut (
        .clk(clk), .rstn(rstn),
        .uart_tx(uart_tx), .uart_rx(uart_rx),
        .led(led), .key(key),
        .i2c_scl({scl2, scl1, scl0}),
        .i2c_sda({sda2, sda1, sda0}),
        .cam1_pclk(cam1_pclk), .cam1_vsync(cam1_vsync),
        .cam1_href(cam1_href), .cam1_data(cam1_data), .cam1_reset(cam1_reset),
        .cam2_pclk(cam2_pclk), .cam2_vsync(cam2_vsync),
        .cam2_href(cam2_href), .cam2_data(cam2_data), .cam2_reset(cam2_reset)
`ifdef SIM_VERILATOR
        , .pc_debug(pc_debug), .magic(magic)
`endif
    );

    // ------------------------------------------------------------------
    // behavioural slaves
    // ------------------------------------------------------------------
    i2c_slave_model #(.ADDR7(7'h2B), .SUBLEN(2), .INIT(8'h00)) u_hdmi (
        .clk(clk), .rst(~rstn), .scl(scl0), .sda(sda0));

    i2c_slave_model #(.ADDR7(7'h50), .SUBLEN(1), .INIT(8'hA5)) u_eep (
        .clk(clk), .rst(~rstn), .scl(scl0), .sda(sda0));

    /* OV5640 style sensors: 16 bit register address space */
    i2c_slave_model #(.ADDR7(7'h3C), .SUBLEN(2), .MEM_AW(16), .INIT(8'h00)) u_cam1 (
        .clk(clk), .rst(~rstn), .scl(scl1), .sda(sda1));

    i2c_slave_model #(.ADDR7(7'h3C), .SUBLEN(2), .MEM_AW(16), .INIT(8'h80)) u_cam2 (
        .clk(clk), .rst(~rstn), .scl(scl2), .sda(sda2));

`ifdef SIM_VERILATOR
    reg [31:0] cyc, iss;
    always @(posedge clk) begin
        if (!rstn) begin
            cyc <= 32'd0;
            iss <= 32'd0;
        end else begin
            cyc <= cyc + 32'd1;
            iss <= iss + (dut.u_cpu.do_pop ? 32'd1 : 32'd0);
        end
    end
    assign p_cyc = cyc;
    assign p_iss = iss;
    assign p_redir = 32'd0;
    assign p_memstall = 32'd0;
    assign p_ldstall = 32'd0;
    assign p_dual = 32'd0;
`endif
endmodule
