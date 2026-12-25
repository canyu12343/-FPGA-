// Isolated, clock-scaled packet, phase, UART and CRC trace.
module tb_lab_meter_v10;
 reg tx=0,rst=1,link=0;
 always #1 tx=~tx;
 wire en,pin;
 wire [7:0] data;
 wire [23:0] gray;
 wire [3:0] phase;
 lab_emitter_v10 #(.STEP_BIT(18)) src(tx,rst,link,en,data,phase,gray);
 lab_meter_v10 #(.PERIOD(12000)) stat(tx,rst,link,1'b1,1'b1,1'b1,
     5'd17,5'd1,16'h796d,phase,gray,pin);
 integer counts,cycles,i,j,now,length,ds;
 reg was;
 reg [7:0] word;
 initial begin
   counts=0;cycles=0;was=0;length=0;ds=0;
   repeat(8)@(negedge tx);
   rst=0;link=1;
   repeat(2180000)begin
     @(negedge tx);
     if(en)begin
       if(!was)begin
         if(cycles-now<1505 && counts>0)$fatal(1,"IFG");
         now=cycles;
         $write("\nPK %0d %0d ",phase,cycles);
         counts=counts+1;
       end
       $write("%02x",data);
       length=length+1;
     end else if(was)begin
       if(length!=1494)$fatal(1,"size %0d",length);
       length=0;
     end
     was=en;
     cycles=cycles+1;
   end
   // 2^18 cycles per phase, trigger on the first eligible clock.
   if(phase!=8 || counts!=3+21+63+101+101+3 || en || ds<3600)$fatal(1,"incomplete %0d %0d",counts,ds);
   $display("\nPASS %0d %0d",counts,ds);$finish;
 end
 integer f;
 initial begin
   f=$fopen("uart.bin","wb");
   @(negedge rst);
   forever begin
     @(negedge pin);repeat(14)@(negedge tx);
     if(pin!==0)$fatal(1,"start");
     for(j=0;j<8;j=j+1)begin repeat(29)@(negedge tx);word[j]=pin;end
     repeat(29)@(negedge tx);if(!pin)$fatal(1,"stop");
     repeat(29)@(negedge tx);if(!pin)$fatal(1,"stop2");
     $fwrite(f,"%c",word);ds=ds+1;
   end
 end
endmodule
