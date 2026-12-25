`timescale 1ns/1ps
// Negative probes for the current Arch 5 RTL. Every diagnostic prints its acceptance criterion.
module tb_review_latency_v7;
reg clk=0, rst=0;
always #5 clk=~clk;
integer i,x,y,t;
reg av=0,asof=0;
integer ac=0;
wire ao;
ad_census7_omni #(.IMG_W(16),.IMG_H(8),.DMAX(8)) ad(.clk(clk),.rst_n(rst),
.in_valid(av),.in_sof(asof),.in_eol(av && i%16==15),.in_left(8'd110),.in_right(8'd110),.out_valid(ao));
always @(negedge clk) if(ao) ac=ac+1;
reg [79:0] scores;
subpixel_lrc_med_omni #(.IMG_W(16),.IMG_H(8),.DMAX(8)) post(.clk(1'b0),.rst_n(rst),
.in_valid(1'b0),.in_sof(1'b0),.in_eol(1'b0),.in_luma(8'd0),.in_s_vec(scores));
reg cv=0,cs=0;
reg [15:0] cd;
wire co;
ccl_3d_locator #(.IMG_W(48),.IMG_H(2)) cc(.clk(clk),.rst_n(rst),.in_valid(cv),
.in_sof(cs),.in_eol(cv && x==47),.in_disp_q4(cd),.cfg_d_min_q4(16'd160),.cfg_d_max_q4(16'd800),
.cfg_min_area(16'd2),.cfg_iir_en(1'b0),.out_valid(co));
reg ov=0,os=0;
reg [15:0] od;
wire [1:0] alert;
obstacle_5sector #(.IMG_W(1280),.IMG_H(720)) ob(.clk(clk),.rst_n(rst),
.in_valid(ov),.in_sof(os),.in_eol(ov && x==1279),.in_disp_q4(od),.cfg_warn_q4(16'd300),
.cfg_danger_q4(16'd400),.cfg_min_hits(16'd32),.out_global_alert(alert));
reg vs1=0,vs2=0;
stereo_sync_align sy(.clk(clk),.rst_n(rst),.cam1_vsync(vs1),.cam2_vsync(vs2),.cam1_href(1'b0),.cam2_href(1'b0));
reg [7:0] bytes [0:17];
reg [7:0] rx;
reg rv=0,rs=0,re=0;
integer nwr=0,err=0;
udp_packet_framer udp(.clk(clk),.rst_n(rst),.tx_start(1'b0),.tx_msg_type(8'd0),.tx_frame_id(8'd0),.tx_row_id(16'd0),
.tx_payload_len(16'd0),.tx_pay_byte(8'd0),.udp_rx_valid(rv),.udp_rx_byte(rx),.udp_rx_sop(rs),.udp_rx_eop(re));
always @(posedge clk) begin
 if(udp.lut_wr_en) nwr=nwr+1;
 if(udp.rx_pkt_err) err=err+1;
end

initial begin
 scores={8{10'd100}}; scores[19:10]=10'd1; scores[29:20]=10'd1;
 repeat(4) @(negedge clk); rst=1;
 if (post.wta_best_d!==1) $fatal(1,"WTA tie");
 $display("WTA tie d=1,2 expected=1 got=%0d",post.wta_best_d);
 vs1=1; @(negedge clk); vs1=0;
 repeat(99) @(negedge clk); vs2=1; @(negedge clk); vs2=0; repeat(4) @(negedge clk);
 if (sy.out_sync_zero_lock!==0) $fatal(1,"VSYNC separated");
 $display("VSYNC separated by 100 cycles in blanking, HREF absent: zero_lock=%b (cannot establish zero)",sy.out_sync_zero_lock);
 for(i=0;i<18;i=i+1) bytes[i]=0;
 bytes[0]=8'haa;bytes[1]=8'h55;bytes[2]=8'h10;bytes[6]=8'd8;
 for(i=0;i<18;i=i+1) begin rv=1;rs=(i==0);re=(i==17);rx=bytes[i]; @(negedge clk);end
 rv=0;rs=0;re=0; repeat(3) @(negedge clk);
 if (err!==1 || nwr!==0) $fatal(1,"Bad LUT CRC");
 $display("Bad LUT CRC: errors=%0d writes=%0d (expected 1 and 0 active writes)",err,nwr);
 for(y=0;y<2;y=y+1) for(x=0;x<48;x=x+1) begin
  cv=1;cs=(y==0 && x==0);cd=(y==0 && ((x<30 && x%2==0) || (x>=32 && x<40)))?480:0;
  @(negedge clk);
 end
 cv=0;cs=0;t=0;while(!co && t<1200) begin @(negedge clk);t=t+1;end
 if (cc.out_found!==1 || cc.out_area!==8 || cc.out_x0!==32 || cc.out_x1!==39) $fatal(1,"CCL 15");
 $display("CCL 15 specks followed by 8px bar: expected area=8 x=32..39, got found=%b area=%0d x=%0d..%0d",cc.out_found,cc.out_area,cc.out_x0,cc.out_x1);
 for(y=0;y<2;y=y+1) for(x=0;x<48;x=x+1) begin
  cv=1;cs=(y==0 && x==0);cd=(x%12<6)?480:0; @(negedge clk);
 end
 cv=0;cs=0;t=0;while(!co && t<1200) begin @(negedge clk);t=t+1;end
 if (cc.out_obj_valid!==4'b1111) $fatal(1,"CCL four");
 $display("CCL four targets valid=%b EOF to valid cycles=%0d",cc.out_obj_valid,t);
 for(i=0;i<256;i=i+1) begin av=1;asof=(i==0 || i==128); @(negedge clk);end
 av=0;asof=0;repeat(100) @(negedge clk);
 if (ac!==256) $fatal(1,"AD two");
 $display("AD two gapless 16x8 frames expected=256 got=%0d",ac);
 for(i=65535;i<=65537;i=i+1) begin
  for(y=0;y<720;y=y+1) for(x=0;x<1280;x=x+1) begin
   ov=1;os=(x==0 && y==0);od=(x<256 && y*256+x<i)?480:0;@(negedge clk);
  end
  ov=0;os=0;t=0;
  while(ob.out_valid!==1 && t<16) begin @(negedge clk);t=t+1;end
  if(ob.out_valid!==1 || alert!==2 || ob.out_sector_alert[1:0]!==2 ||
     ob.out_frame_valid_cnt!==i || ob.s2_danger[0]!==i)
     $fatal(1,"danger count=%0d alert=%0d measured=%0d",i,alert,ob.out_frame_valid_cnt);
  $display("T7 count=%0d alert=%0d latency=%0d",i,alert,t);
 end
 $display("ALL_PASS tb_review_latency_v7");
 $finish;
end
endmodule
