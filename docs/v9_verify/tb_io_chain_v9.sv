// Protocol simulation. PLL synthesizer and ODDR are ideal. Mock only link/lock
// approval, plus camera sources. All actual capture, ownership and TX logic runs.
`timescale 1ns/1ps
module io_clocks_v8(input clk,output reg pix=0,tx=0,output locked);
  always #7 pix=!pix;
  always #4 tx=!tx;
  assign locked=1;
endmodule
module reset_v8(input clk,arst,output reg rst=1);
 always @(posedge clk or posedge arst) rst<=arst;
endmodule
module GTP_ODDR_E1(input CLK,CE,RS,D0,D1,output reg Q);
 reg next_d;
 always @(posedge CLK)begin Q<=D0;next_d<=D1;end
 always @(negedge CLK) Q<=next_d;
endmodule
module tb_io_chain_v9;
 reg clk=0,rstn=0,pclk=0;
 wire p2;
 always #9 clk=!clk;
 always #8 pclk=!pclk;
 assign #2 p2=pclk;
 reg vs=0,href=0;
 reg [7:0] dl=0,dr=0;
 wire [3:0] txd;
 wire tc,en;
 wire [7:0] led;
 tri1 hd_scl,hd_sda,mdio;
 io_v9 dut(.clk(clk),.rstn(rstn),.key(1'b1),.uart_rx(1'b1),.led(led),
   .cam1_pclk(pclk),.cam1_href(href),.cam1_vsync(vs),.cam1_data(dl),
   .cam2_pclk(p2),.cam2_href(href),.cam2_vsync(vs),.cam2_data(dr),
   .txd(txd),.txc(tc),.txctl(en),.hd_scl(hd_scl),.hd_sda(hd_sda),.mdio(mdio));
 integer f,y,x,bytes=0;
 integer dx,dy,total=0,displays=0;
 reg [3:0] lo;
 reg ctl;
 always @(posedge tc)begin #1;lo=txd;ctl=en;end
 always @(negedge tc)begin
   #1;
   if(ctl) begin
      if(!en || ^{txd,lo}===1'bx)$fatal(1,"invalid DDR");
      $fwrite(f,"%c",{txd,lo});bytes=bytes+1;
   end
 end
 task boundary;
 begin
   @(negedge pclk);vs=1;repeat(4)@(negedge pclk);vs=0;repeat(96)@(negedge pclk);
 end endtask
 reg [15:0] a,b;
 initial begin
   f=$fopen("chain.bin","wb");
   force dut.stream_ok=1;
   force dut.link=1;
   #500;rstn=1;#500;
   // Two line pulses establish the real HREF period ahead of the first VSYNC.
   repeat(2) begin
     @(negedge pclk);href=1;repeat(24)@(negedge pclk);href=0;repeat(8)@(negedge pclk);
   end
   boundary();
   if(dut.arm!==1)$fatal(1,"first arm");
   boundary();
   for(y=0;y<480;y=y+1)begin
     for(x=0;x<640;x=x+1)begin
        a=(x*71+y*179);b=(x*11+y*557+765);
        href=1;dl=a[15:8];dr=b[15:8];@(negedge pclk);
        dl=a[7:0];dr=b[7:0];@(negedge pclk);
     end
     href=0;repeat(3)@(negedge pclk);
   end
   boundary();
   if(dut.fid!=2 || !dut.pub)$fatal(1,"commit %d %d %d",dut.fid,dut.pub,dut.good);
   wait(dut.done);
   repeat(5)@(negedge tc);
   $fclose(f);
   if(dut.underflow!==0 || dut.overflow!==0)$fatal(1,"preview or capture error");
   if(displays<1 || total%614400!=0)$display("HDMI pixel count while MAC finishes=%0d",total);
   if(displays<1)$fatal(1,"no complete simultaneous scan");
   if(bytes!=648000)$fatal(1,"wire length %d",bytes);
   $display("PASS paired DVP RGB565 to RGMII wire, frame 2, 480 packets");
   $finish;
 end
 function automatic [7:0] value(input integer ix,input integer iy);
   integer rr,gg,bb;
   reg [15:0] z;
   begin
      z=ix>=640?(ix-640)*11+iy*557+765:ix*71+iy*179;
      rr=(z>>11)&31;gg=(z>>5)&63;bb=z&31;
      value=(8*rr+(rr>>2)+8*gg+2*(gg>>4)+8*bb+(bb>>2))>>2;
   end
 endfunction
 reg valid;
 reg [7:0] expect_y;
 // RGB, sync and valid are registered one clock after the RAM address.
 always @(posedge dut.pix) begin
    #1;
    if(!dut.prst && valid && dy>=120 && dy<600 && dx<1280) begin
        expect_y=value(dx,dy-120);
        if(!dut.de_out || {dut.r_out,dut.g_out,dut.b_out}!=={3{expect_y}})
          $fatal(1,"wrong HDMI pixel x=%d y=%d rgb=%h want=%h",dx,dy,dut.g_out,expect_y);
        total=total+1;
        if(dx==1279 && dy==599) begin
           if(total%614400)$fatal(1,"partial scan");
           displays=displays+1;
           $display("PASS native HDMI scan %0d, checked %0d luma samples",displays,total);
        end
    end
    dx=dut.preview.x==0 ? 1649:dut.preview.x-1;
    dy=dut.preview.x==0 ? (dut.preview.y==0 ? 749:dut.preview.y-1):dut.preview.y;
    valid=dut.live && !dut.prst;
 end
 initial #40000000 $fatal(1,"timeout");
endmodule
