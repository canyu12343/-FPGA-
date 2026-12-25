// Compare OSC9 before and after host-specific addressing. The only
// allowed differences are DA, IPv4 destination/checksum and MAC FCS.
module tb_direct_mac_v10;
 reg clk=0,rst=1,start=0;
 always #4 clk=~clk;
 reg [511:0] cert=0;
 reg [95:0] meta=0;
 reg [55:0] datum;
 wire busy,done,en,oldbusy,olddone,olden;
 wire [7:0] off,octet,oldoff,oldoct;
 contest_mac_v9 dut(clk,rst,start,cert,meta,busy,done,off,datum,en,octet);
 mac_reference_v9 ref0(clk,rst,start,cert,meta,oldbusy,olddone,oldoff,datum,olden,oldoct);
 integer bytes=0,tx=0,cycle=0,prev=-100,last=0,j,k;
 reg [31:0] prng=32'h82ef1907;
 always @(posedge clk)begin
    cycle=cycle+1;
    if(cycle>72000)$fatal(1,"stuck MAC");
    prng<={prng[30:0],prng[2]^prng[13]^prng[29]^prng[31]};
    datum<={prng,8'hfa,off,prng[7:0]};
 end
 always @(negedge clk) if(!rst)begin
    if({busy,done,en,off}!=={oldbusy,olddone,olden,oldoff})$fatal(1,"flow changed");
    if(en)begin
       if(bytes==0)begin
          if(cycle-prev<13)$fatal(1,"short IFG");
          $write("TX %0d %0d ",tx,meta[63:48]);
       end
       if((bytes<8 || (bytes>13 && bytes<32) || (bytes>33 && bytes<38) ||
           (bytes>41 && bytes<1490)) && octet!==oldoct)$fatal(1,"wire data changed %0d",bytes);
       if((^octet)===1'bx)$fatal(1,"x");
       $write("%02x",octet);
       bytes=bytes+1;prev=cycle;
    end else if(bytes)begin
       if(bytes!=1494)$fatal(1,"truncated packet");
       $display("");tx=tx+1;bytes=0;
    end
 end
 initial begin
   repeat(5)@(negedge clk); #1 rst=0;
   for(j=0;j<36;j=j+1)begin
      for(k=0;k<16;k=k+1)cert[32*k+:32]=prng+32'hf340ae23*j+k;
      meta[95:64]=32'hca000000+j;
      meta[63:48]=(j%3==2) ? 1599 : ((j%3==1) ? 0 : (1+j*43));
      meta[47:32]=(j%3==2) ? 16'hffff : 16'h0000;
      meta[31:0]=(j%3==2) ? prng : 0;
      start=1; @(negedge clk);#1 start=0;
      while(!done)begin @(negedge clk);#1;end
      @(negedge clk);#1;
   end
   if(tx!=36)$fatal(1,"number of packets");
   $display("PASS direct MAC");$finish;
 end
endmodule
