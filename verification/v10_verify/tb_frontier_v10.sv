// Numeric stream only. Input is synthetic. No generated images or DUT peeks.
module tb_frontier_v10 #(parameter W=4,H=3);
  reg clk=0,rst_n=0,v=0,sof=0,eol=0,fg=0;
  reg [15:0] q=0,cut=0;
  wire done,bad,closing;
  wire [19:0] n,k;
  wire [719:0] top;
  wire [179:0] blob;
  frontier_ccl_v10 #(.W(W),.H(H)) dut(clk,rst_n,v,sof,eol,fg,q,cut,done,bad,n,k,top,closing,blob);
  always #1 clk=~clk;
  always @(negedge clk)if(rst_n && closing)$display("B %045x",blob);
  integer frames,i,j,rc,gap,mal,cycles,extra;
  integer stdin=32'h80000000;
  reg [23:0] token;
  initial begin
    repeat(5)@(negedge clk);rst_n=1;
    rc=$fscanf(stdin,"%d",frames);
    if(rc!=1)$fatal(1,"missing frames");
    for(i=0;i<frames;i=i+1)begin
      rc=$fscanf(stdin,"%d %d",cut,mal);
      if(rc!=2)$fatal(1,"missing profile");
      for(j=0;j<W*H;j=j+1)begin
        rc=$fscanf(stdin,"%h",token);
        if(rc!=1)$fatal(1,"bad input");
        gap=token[23:17];
        v=0;
        repeat(gap)@(negedge clk);
        v=1;sof=j==0;eol=(j%W==W-1)^((mal==1)&&(j==W-1));
        fg=token[16];q=token[15:0];
        @(negedge clk);
      end
      v=mal==2;sof=0;eol=0;
      cycles=0;
      while(!done && cycles<=W+20)begin
        @(negedge clk);cycles=cycles+1;v=0;
      end
      if(done!==1 || cycles!=W+8)$fatal(1,"wrong deadline");
      $display("D %0d %0d %0d %0d %0180x",i,n,k,bad,top);
      @(negedge clk);
      if(done)$fatal(1,"duplicate completion");
    end
    $display("DRAINED");$finish;
  end
endmodule
