`timescale 1ns/1ps
module curve_cases #(parameter D=96,F=6,S=1,N=2500)(output reg passed);
 localparam G=(D+7)/8;
 reg clk=0,rst=1,v=0;
 always #4 clk=~clk;
 reg [D*10-1:0] c;
 reg [D-1:0] m;
 reg [G*18-1:0] win;
 reg [7:0] best;
 wire [9:0] gain;
 wire [16:0] rem;
 wire neg,interior;
 sgm_local_curve_v9 #(.DMAX(D),.FRAC(F),.STRICT_C63(S)) dut(
    clk,!rst,v,c,m,win,best,gain,rem,neg,interior);
 integer i,j,k,ix,cm,cp,c0,g,mag,ref_rem,leader,dd,gd,gv;
 integer tested,skipped,empty;
 reg expected_interior;
 reg [28:0] held;
 reg [D-1:0] seen;
 initial begin
    passed=0;tested=0;skipped=0;empty=0;best=255;seen=0;
    repeat(3)@(negedge clk);
    for(i=0;i<N;i=i+1) begin
       rst=i>2*D && i%407==0;
       v=i<2*D || i%7!=0;
       for(j=0;j<D;j=j+1) begin
          c[j*10+:10]=$urandom;
          m[j]=$urandom;
       end
       if(i<2*D) begin
          m='1;
          for(j=0;j<D;j=j+1)c[j*10+:10]=1+(j*113)%1023;
          c[(i%D)*10+:10]=0;
          if(i<D && i>0)m[i-1]=0;
       end else case(i%11)
          0: m='0;
          1: c='1;
          2: c='0;
          3: begin c='1;m='1;c[((i*43)%D)*10+:10]=0;end
          4: begin m='0;m[(i*29)%D]=1;end
       endcase
       // A scalar lexicographic reference scans legal candidates only.
       leader=255;gv=1024;
       for(j=0;j<G;j=j+1) begin
          gd=255;dd=1024;
          for(k=0;k<8;k=k+1) begin
             ix=j*8+k;
             if(ix<D && m[ix] && c[ix*10+:10]<dd) begin
                dd=c[ix*10+:10];gd=ix;
             end
          end
          if(dd<gv)begin gv=dd;leader=gd;end
          win[j*18+:18]=gd==255 ? {10'd1023,8'd255}:{dd[9:0],gd[7:0]};
       end
       cm=0;cp=0;c0=0;expected_interior=0;
       if(leader<D) begin
          c0=c[leader*10+:10];
          if(leader>0) cm=c[(leader-1)*10+:10];
          if(leader+1<D) cp=c[(leader+1)*10+:10];
          if(leader>0 && leader+1<D)
            expected_interior=!S || (m[leader-1] && m[leader+1]);
       end
       g=(cm>=cp?cm:cp)-c0;
       if(g<0) g=0;
       mag=cm>cp?cm-cp:cp-cm;
       ref_rem=(mag<<(F-1))+(g>>1);
       held={gain,rem,neg,interior};
       @(posedge clk);
       if(rst) best<=8'hff;else if(v) best<=leader;
       #1;
       if(rst) begin
          if({gain,rem,neg,interior}!==0)$fatal(1,"reset");
       end else if(v) begin
          if(gain!==g[9:0] || rem!==ref_rem[16:0] || neg!==(cm<cp) || interior!==expected_interior)
             $fatal(1,"D=%0d F=%0d S=%0d i=%0d d=%0d gain=%0d/%0d rem=%0d/%0d sign=%0d intr=%0d",D,F,S,i,leader,gain,g,rem,ref_rem,neg,interior);
          tested=tested+1;
          if(leader<D) seen[leader]=1;else empty=empty+1;
       end else begin
          skipped=skipped+1;
          if({gain,rem,neg,interior}!==held)$fatal(1,"bubble changed result");
       end
       @(negedge clk);
    end
    if(!(&seen) || empty<10 || skipped<10)$fatal(1,"coverage failure");
    $display("PASS curve D=%0d Q%0d strict=%0d tokens=%0d stalls=%0d invalid=%0d",D,F,S,tested,skipped,empty);
    passed=1;
 end
endmodule
module tb_local_curve_v9;
 wire [5:0] ok;
 curve_cases #(13,4,1) c0(ok[0]);
 curve_cases #(32,6,1) c1(ok[1]);
 curve_cases #(64,4,1) c2(ok[2]);
 curve_cases #(96,6,1) c3(ok[3]);
 curve_cases #(96,6,0) c4(ok[4]);
 curve_cases #(128,6,1) c5(ok[5]);
 initial begin wait(&ok);$display("PASS all 6 local-curve configurations");$finish;end
 initial #30000 $fatal(1,"timeout");
endmodule
