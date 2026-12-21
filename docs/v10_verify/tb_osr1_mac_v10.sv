// Procedural source only. The one-cycle SRAM read matches the payload queue.
// Write only the verifiable synthetic MAC symbols into the private staging area.
module tb_osr1_mac_v10;
  reg clk=0,rst=1,start=0;
  always #4 clk=~clk;
  wire busy,done,en;
  wire [7:0] addr,tx;
  reg [55:0] tuple[0:307199];
  reg [55:0] current;
  reg [511:0] trailer[0:0];
  reg [95:0] metadata[0:1199];
  integer k=0,j=0,c=0,b=0,last=-100;
  wire [95:0] meta=metadata[k];
  contest_mac_v9 #(.EPOCH(16'd89)) dut(clk,rst,start,trailer[0],meta,busy,done,addr,current,en,tx);
  always @(posedge clk) begin
    c=c+1;
    if (c>1850000)$fatal(1,"deadline");
    if(k<1200)current<=tuple[256*k+addr];
  end
  integer fd;
  always @(negedge clk) if(!rst)begin
    if(en)begin
      if(b==0 && c-last<13)$fatal(1,"short Ethernet IFG");
      if((^tx)===1'bx)$fatal(1,"unknown octet");
      $fwrite(fd,"%c",tx);
      b=b+1;
      last=c;
    end else if(b)begin
      if(b!=1494 || j!=k)$fatal(1,"packet framing");
      j=j+1;b=0;
    end
  end
  initial begin
    $readmemh("src_pixels.hex",tuple);
    $readmemh("src_cert.hex",trailer);
    $readmemh("src_meta.hex",metadata);
    fd=$fopen("osr_tx.bin","wb");
    if(!fd)$fatal(1,"file");
    repeat(5)@(negedge clk);#1 rst=0;
    for(k=0;k<1200;k=k+1)begin
      start=1; @(negedge clk); #1 start=0;
      while(!done)begin @(negedge clk); #1;end
      @(negedge clk);#1;
    end
    if(j!=1200)$fatal(1,"missing packet");
    $fclose(fd);
    $display("PASS OSR1 complete frame %0d",j);
    $finish;
  end
endmodule
