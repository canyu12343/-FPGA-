module tb_video_v8;
 reg tx=0,pix=0,rst=1,start=0,tap=0,done=0;
 always #3 tx=!tx;
 always #5 pix=!pix;
 reg [15:0] pair;
 wire [23:0] rgb;
 wire de,hs,vs,live;
 preview_v8 dut(tx,rst,start,done,tap,pair,pix,rst,1'b0,rgb,de,hs,vs,live);
 integer i,j,k,active=0,hsn=0,vsn=0,n=0;
 reg [7:0] expected;
 initial begin
   #42;rst=0;
   @(negedge tx);start=1;@(negedge tx);start=0;
   for(i=0;i<19200;i=i+1)begin
     pair={~i[7:0],i[7:0]};tap=1;@(negedge tx);
   end
   tap=0;done=1;@(negedge tx);done=0;
   wait(live);repeat(2)@(posedge pix);
   for(j=0;j<750;j=j+1)for(i=0;i<1650;i=i+1)begin
     @(negedge pix);
     if(de!==(i<1280 && j<720) || hs!==(i>=1390 && i<1430) || vs!==(j>=725 && j<730))
        $fatal(1,"sync %d %d",i,j);
     if(de) active=active+1;
     if(hs) hsn=hsn+1;
     if(vs) vsn=vsn+1;
     k=((j-120)/4)*160+((i%640)/4);
     expected=(j>=120 && j<600 && i<1280)?(i>=640?~k[7:0]:k[7:0]):0;
     if(rgb!=={3{expected}}) $fatal(1,"pixel %d %d %h %h",i,j,rgb,expected);
   end
   if(active!=921600 || hsn!=30000 || vsn!=8250)$fatal(1,"raster totals");
   $display("PASS full 1650x750 HDMI timing and dual-eye pixel map");
   $finish;
 end
 initial #27000000 $fatal(1,"timeout");
endmodule
