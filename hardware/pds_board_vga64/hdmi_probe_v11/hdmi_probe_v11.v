// Isolated diagnostic only. No sensor, memory or Ethernet data path.
module hdmi_probe_v11(
    input clk, input rstn, output uart_tx, output cam1_reset, output cam2_reset,
    inout hd_scl, inout hd_sda, output rstn_out, output pix_clk,
    output [7:0] r_out, output [7:0] g_out, output [7:0] b_out,
    output de_out, output hs_out, output vs_out
);
    // build.ps1 changes this literal only in a private build directory.
    localparam integer FULL=0;
    assign cam1_reset=1'b0;
    assign cam2_reset=1'b0;
    wire pix, locked;
    GTP_GPLL #(.CLKIN_FREQ(27.0),.STATIC_RATIOI(1),.STATIC_RATIOM(2),
        .STATIC_RATIOF(22.0),.STATIC_DUTYF(22),
        .STATIC_RATIO0(FULL ? 8.0 : 16.0),.STATIC_DUTY0(FULL ? 8 : 16)) video(
        .CLKIN1(clk),.CLKOUT0(pix),.LOCK(locked),.RST(1'b0),
        .CLKIN_SEL(1'b0),.CLKIN2(1'b0),.CLKFB(1'b0),.PLL_PWD(1'b0),
        .CLKOUT0_SYN(1'b0),.DPS_CLK(1'b0),.DPS_EN(1'b0),.DPS_DIR(1'b0),
        .APB_CLK(1'b0),.APB_RST_N(1'b0),.APB_ADDR(5'd0),.APB_SEL(1'b0),
        .APB_EN(1'b0),.APB_WRITE(1'b0),.APB_WDATA(16'd0));
    wire arst=!locked || !rstn;
    reg [3:0] sr, vr;
    always @(posedge clk or posedge arst)
        if (arst) sr<=4'hf; else sr<={sr[2:0],1'b0};
    always @(posedge pix or posedge arst)
        if (arst) vr<=4'hf; else vr<={vr[2:0],1'b0};
    wire frame_toggle;
    wire [26:0] pixels;
    probe_pattern #(.FULL(FULL)) bars(pix,vr[3],pixels[26:3],
        pixels[2],pixels[1],pixels[0],frame_toggle);
    probe_pads pads(pix,pixels,pix_clk,{r_out,g_out,b_out,de_out,hs_out,vs_out});
    wire [5:0] step;
    wire [2:0] fault;
    wire [7:0] echo_value, status;
    wire [15:0] samples;
    probe_control ctl(clk,sr[3],hd_scl,hd_sda,rstn_out,
        step,fault,echo_value,status,samples);
    probe_report #(.FULL(FULL)) report0(clk,sr[3],frame_toggle,step,
        fault,echo_value,status,samples,uart_tx);
endmodule

// Use the same I/O primitive for data, sync, enable and the forwarded clock.
// New data launches on the first half of a cycle and is held through both
// halves. The receiver sees a rising edge in the middle of the data window.
module probe_pads(input pix, input [26:0] pixels, output pix_clk, output [26:0] pads);
    GTP_ODDR_E1 #(.ODDR_MODE("SAME_EDGE")) clock_pin(.CLK(pix),.D0(1'b0),.D1(1'b1),
        .CE(1'b1),.RS(1'b0),.Q(pix_clk));
    genvar i;
    generate for (i=0; i<27; i=i+1) begin: each_pin
        GTP_ODDR_E1 #(.ODDR_MODE("SAME_EDGE")) video_pin(.CLK(pix),
            .D0(pixels[i]),.D1(pixels[i]),.CE(1'b1),.RS(1'b0),.Q(pads[i]));
    end endgenerate
endmodule
