// Standalone dual live view. No DDR, compute clock or network is needed.
module hdmi_live_v15(
    input clk,rstn,uart_rx,output uart_tx,output cam1_reset,cam2_reset,
    input cam1_pclk,cam1_vsync,cam1_href,input [7:0] cam1_data,
    input cam2_pclk,cam2_vsync,cam2_href,input [7:0] cam2_data,
    inout [2:1] i2c_scl,i2c_sda,inout hd_scl,hd_sda,output rstn_out,pix_clk,
    output [7:0] r_out,g_out,b_out,output de_out,hs_out,vs_out
);
    wire pix, locked;
    GTP_GPLL #(.CLKIN_FREQ(27.0),.STATIC_RATIOI(1),.STATIC_RATIOM(2),
        .STATIC_RATIOF(22.0),.STATIC_DUTYF(22),
        .STATIC_RATIO0(16.0),.STATIC_DUTY0(16)) video(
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

    wire [5:0] step;
    wire [2:0] fault;
    wire [7:0] echo_value, status;
    wire [15:0] samples;
    probe_control ctl(clk,sr[3],hd_scl,hd_sda,rstn_out,
        step,fault,echo_value,status,samples);

    reg [22:0] por;
    always @(posedge clk) begin
        if(sr[3]) por<=0;
        else if(!por[22]) por<=por+1'b1;
    end
    assign cam1_reset=por[22];
    assign cam2_reset=por[22];
    wire a,b,ini,ael,unused_scl,unused_sda;
    wire [3:0] errors;
    ov5640_dual_init_sync #(.FRAME_SYNC(1),.CLK_FREQ(27000000),
        .POR_CYCLES(675000),.RST_CYCLES(270000),.AE_CYCLES(27000000)) u_init(
        .clk(clk),.rst(sr[3] || !por[22]),.i2c_scl({i2c_scl,unused_scl}),
        .i2c_sda({i2c_sda,unused_sda}),.cam1_ok(a),.cam2_ok(b),
        .vsync1(cam1_vsync),.vsync2(cam2_vsync),
        .vts_valid(1'b0),.vts_eye(1'b0),.vts_value(16'd984),
        .ae_locked(ael),.init_done(ini),.ev_apply(1'b0),.ev_e(20'd0),
        .ev_g(10'd0),.err_flags(errors));
    wire blank,frame_toggle,ll,rl,lt,rt,lbad,rbad;
    wire [7:0] l,r;
    wire [16:0] read_addr;
    wire [26:0] pixels;
    wire [1:0] mode,request;
    wire hold_camera=sr[3] || !por[22] || !ini;
    live_eye_v15 left(cam1_pclk,hold_camera,cam1_vsync,cam1_href,cam1_data,
        pix,vr[3],blank,read_addr,l,ll,lt,lbad);
    live_eye_v15 right(cam2_pclk,hold_camera,cam2_vsync,cam2_href,cam2_data,
        pix,vr[3],blank,read_addr,r,rl,rt,rbad);
    live_mode control(clk,sr[3],uart_rx,request);
    live_scan scan(pix,vr[3],request,mode,blank,frame_toggle,read_addr,l,r,ll,rl,pixels);
    live_pads pads(pix,mode[0],pixels,pix_clk,{r_out,g_out,b_out,de_out,hs_out,vs_out});
    live_report report0(clk,sr[3],frame_toggle,step,fault,echo_value,status,samples,
        lt,rt,{a,b,ini,ael,ll,rl,mode},{2'b0,errors,lbad,rbad},uart_tx);
endmodule

module live_pads(input pix,input phase, input [26:0] pixels, output pix_clk, output [26:0] pads);
    GTP_ODDR_E1 #(.ODDR_MODE("SAME_EDGE")) clock_pin(.CLK(pix),.D0(1'b0),.D1(1'b1),
        .CE(1'b1),.RS(1'b0),.Q(pix_clk));
    reg [26:0] prior;
    always @(posedge pix) prior<=pixels;
    wire [26:0] d0=phase ? prior : pixels;
    genvar i;
    generate for (i=0; i<27; i=i+1) begin: each_pin
        GTP_ODDR_E1 #(.ODDR_MODE("SAME_EDGE")) video_pin(.CLK(pix),
            .D0(d0[i]),.D1(pixels[i]),.CE(1'b1),.RS(1'b0),.Q(pads[i]));
    end endgenerate
endmodule
