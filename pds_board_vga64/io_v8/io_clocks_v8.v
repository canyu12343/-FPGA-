module io_clocks_v8(input clk,output pix,tx,locked);
 wire l0,l1,l2,ref40;
 assign locked=l0 && l1 && l2;
 // VCO 1188, 1080 and 1000 MHz. Use independent clocks, including cable absent.
 GTP_GPLL #(.CLKIN_FREQ(27.0),.STATIC_RATIOI(1),.STATIC_RATIOM(2),
   .STATIC_RATIOF(22.0),.STATIC_DUTYF(22),.STATIC_RATIO0(16.0),.STATIC_DUTY0(16)) video(
   .CLKIN1(clk),.CLKOUT0(pix),.LOCK(l0),.RST(1'b0),.CLKIN_SEL(1'b0),.CLKIN2(1'b0),
   .CLKFB(1'b0),.PLL_PWD(1'b0),.CLKOUT0_SYN(1'b0),.DPS_CLK(1'b0),.DPS_EN(1'b0),
   .DPS_DIR(1'b0),.APB_CLK(1'b0),.APB_RST_N(1'b0),.APB_ADDR(5'b0),.APB_SEL(1'b0),
   .APB_EN(1'b0),.APB_WRITE(1'b0),.APB_WDATA(16'b0));
 GTP_GPLL #(.CLKIN_FREQ(27.0),.STATIC_RATIOI(1),.STATIC_RATIOM(2),
   .STATIC_RATIOF(20.0),.STATIC_DUTYF(20),.STATIC_RATIO0(27.0),.STATIC_DUTY0(27)) middle(
   .CLKIN1(clk),.CLKOUT0(ref40),.LOCK(l2),.RST(1'b0),.CLKIN_SEL(1'b0),.CLKIN2(1'b0),
   .CLKFB(1'b0),.PLL_PWD(1'b0),.CLKOUT0_SYN(1'b0),.DPS_CLK(1'b0),.DPS_EN(1'b0),
   .DPS_DIR(1'b0),.APB_CLK(1'b0),.APB_RST_N(1'b0),.APB_ADDR(5'b0),.APB_SEL(1'b0),
   .APB_EN(1'b0),.APB_WRITE(1'b0),.APB_WDATA(16'b0));
 GTP_GPLL #(.CLKIN_FREQ(40.0),.STATIC_RATIOI(1),.STATIC_RATIOM(1),
   .STATIC_RATIOF(25.0),.STATIC_DUTYF(25),.STATIC_RATIO0(8.0),.STATIC_DUTY0(8)) network(
   .CLKIN1(ref40),.CLKOUT0(tx),.LOCK(l1),.RST(~l2),.CLKIN_SEL(1'b0),.CLKIN2(1'b0),
   .CLKFB(1'b0),.PLL_PWD(1'b0),.CLKOUT0_SYN(1'b0),.DPS_CLK(1'b0),.DPS_EN(1'b0),
   .DPS_DIR(1'b0),.APB_CLK(1'b0),.APB_RST_N(1'b0),.APB_ADDR(5'b0),.APB_SEL(1'b0),
   .APB_EN(1'b0),.APB_WRITE(1'b0),.APB_WDATA(16'b0));
endmodule
module reset_v8(input clk,arst,output rst);
 reg [3:0] s;
 always @(posedge clk or posedge arst)
   if(arst) s<=15; else s<={s[2:0],1'b0};
 assign rst=s[3];
endmodule
