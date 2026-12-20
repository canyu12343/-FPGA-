// Loader + actual two-eye LUT/line scheduler/remap. Pixel data is synthetic.
// CHECK=0 is used only to measure the unmodified legacy window, never as PASS.
`timescale 1ns/1ps
module tb_calibrated_remap;
  parameter W=160,H=120,NODE_W=(W+15)/16+1,NODE_H=(H+15)/16+1;
  parameter AHEAD=1,BACK=0,ROWS=64,STALL=0,CHECK=1;
  reg clk=0,rst=0,we=0,wr=0,sof=0,eol=0,ready=0;
  always #5 clk=~clk;
  reg [63:0] nodes[0:NODE_W*NODE_H-1];
  reg [81:0] gold[0:W*H-1];
  reg [63:0] node;
  reg [7:0] gx,gy;
  reg [7:0] pix[0:1];
  wire qv,qs,qe,window,busy;
  wire [11:0] qx,qy;
  wire [1:0] gv,gs,ge,ov,os,oe,ok;
  wire [15:0] px[0:1],py[0:1];
  wire [7:0] data[0:1];
  wire [31:0] miss[0:1],poison[0:1],coll[0:1];
  remap_scheduler_v6 #(.IMG_W(W),.IMG_H(H),.BUF_ROWS(ROWS),.LOOKAHEAD_Y(AHEAD),.LOOKBACK_Y(BACK))
  scheduler(.clk(clk),.rst_n(rst),.flush(1'b0),.wr_valid(wr),.wr_sof(sof),.wr_eol(eol),
    .cfg_lookahead_y(12'd0),.qry_ready(ready),.qry_valid(qv),.qry_sof(qs),.qry_eol(qe),
    .qry_x(qx),.qry_y(qy),.wr_window_ok(window),.sched_busy(busy));
  genvar j;
  generate
    for(j=0;j<2;j=j+1) begin: eye
      grid_lut_interp #(.IMG_W(W),.IMG_H(H)) grid(
        clk,rst,we,gx,gy,node[j*32+:16],node[j*32+16+:16],qv,qs,qe,
        gv[j],gs[j],ge[j],px[j],py[j]);
      remap_bilinear #(.IMG_W(W),.IMG_H(H),.BUF_ROWS(ROWS)) remap(
        clk,rst,wr,sof,eol,pix[j],gv[j],gs[j],ge[j],px[j],py[j],
        ov[j],os[j],oe[j],data[j],ok[j],miss[j],poison[j],coll[j]);
    end
  endgenerate
  integer i,k,x,y,cycle=0,src=0,nq=0,ng=0,nout=0,wrong=0,blocked=0;
  always @(negedge clk) if(rst) begin
    if(qv)begin
      if(qx!==nq%W || qy!==nq/W || qs!==(nq==0) || qe!==(nq%W==W-1))
        $fatal(1,"bad query %d",nq);
      nq=nq+1;
    end
    if(gv[0]!==gv[1] || ov[0]!==ov[1])$fatal(1,"eye skew");
    if(gv[0])begin
      if(ng>=W*H || {py[1],px[1],py[0],px[0]}!==gold[ng][63:0])$fatal(1,"coordinate %d",ng);
      ng=ng+1;
    end
    if(ov[0])begin
      if(nout>=W*H || os!=={2{nout==0}} || oe!=={2{nout%W==W-1}})$fatal(1,"output contract");
      if({ok,data[1],data[0]}!==gold[nout][81:64])begin
        if(CHECK)$fatal(1,"pixel %d got %h predicted %h",nout,{ok,data[1],data[0]},gold[nout][81:64]);
        wrong=wrong+1;
      end
      nout=nout+1;
    end
  end
  initial begin
    $readmemh("grid_pair.hex",nodes);
    $readmemh("expected.hex",gold);
    repeat(5)@(negedge clk);
    rst=1;
    for(i=0;i<NODE_W*NODE_H;i=i+1)begin
      @(negedge clk);
      we=1;gx=i%NODE_W;gy=i/NODE_W;node=nodes[i];
    end
    @(negedge clk);
    we=0;
    while(nout<W*H && cycle<5*W*H)begin
      @(negedge clk);
      ready=!STALL || ((cycle%7)!=3 && (cycle%13)!=4);
      wr=(src<W*H)&&window&&(!STALL || cycle%17!=1);
      if(src<W*H&&!window)blocked=blocked+1;
      x=src%W;y=src/W;
      sof=wr&&src==0;eol=wr&&x==W-1;
      for(k=0;k<2;k=k+1)pix[k]=(37*x+73*y+31*k+((x*y)%113))&255;
      if(wr)src=src+1;
      cycle=cycle+1;
    end
    repeat(5)@(negedge clk);
    if(src!=W*H || nq!=src || ng!=src || nout!=src || busy)$fatal(1,"count/timeout %d %d %d %d",src,nq,ng,nout);
    if(CHECK && (miss[0]!==0 || miss[1]!==0 || poison[0]!==0 || poison[1]!==0 ||
       coll[0]!==0 || coll[1]!==0 || wrong!=0))$fatal(1,"unexpected remap failures");
    if(STALL && ROWS==16 && !blocked)$fatal(1,"did not exercise ring throttle");
    $display("RESULT check=%0d lookahead=%0d lookback=%0d rows=%0d stall=%0d n=%0d wrong=%0d miss=%0d/%0d coll=%0d/%0d throttle=%0d",
              CHECK,AHEAD,BACK,ROWS,STALL,nout,wrong,miss[0],miss[1],coll[0],coll[1],blocked);
    $finish;
  end
endmodule
