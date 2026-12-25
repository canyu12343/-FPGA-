// Independent, integer reference; exercises all 96 disparities and reset/bubbles.
`timescale 1ns/1ps
module tb_cache;
  reg clk=0,rst_n=0,v=0,sof=0;
  reg [575:0] cv;
  reg [83:0] p2;
  wire ready,valid;
  wire [671:0] z;
  sgm_feedback_v6 #(.MODE_II2(0),.MIN_CACHE(1)) dut(clk,rst_n,v,sof,p2,cv,ready,valid,z);
  always #5 clk=~clk;
  integer old[0:95],next_v[0:95];
  integer i,j,k,n,base=0,expect_min,nb,c,limit,done=0,seed=17493;
  function integer lo(input integer a,b);lo=(a<b)?a:b;endfunction
  initial begin
     for(i=0;i<96;i=i+1)old[i]=0;
     repeat(3)@(negedge clk);
     for(n=0;n<16384;n=n+1)begin
         rst_n=(n!=386 && n!=6001);
         v=n<256 || $urandom(seed)%5!=0;
         sof=n==0 || (done%173==0) || n==258 || n==5000 || n==5001;
         for(i=0;i<96;i=i+1)begin
             if(n<32)cv[6*i+:6]=63;
             else if(n<128)cv[6*i+:6]=(i==n-32 ? 0 : 63);
             else if(n<224)cv[6*i+:6]=(i==223-n ? 0 : 63);
             else if(n%127==0)cv[6*i+:6]=0;
             else cv[6*i+:6]=$urandom(seed);
         end
         for(j=0;j<12;j=j+1)p2[j*7+:7]=(n<224 ? 44 : $urandom(seed)%45);
         for(i=0;i<96;i=i+1)begin
             nb=old[i];
             if(i>0)nb=lo(nb,old[i-1]+8);
             if(i<95)nb=lo(nb,old[i+1]+8);
             c=cv[i*6+:6];
             limit=p2[(i/8)*7+:7];
             next_v[i]=!rst_n ? 0 : (!v ? old[i] : (sof ? c : c+lo(nb-base,limit)));
         end
         @(negedge clk);
         if(ready!==1 || valid!==(rst_n && v))$fatal(1,"control %d",n);
         base=127;
         for(j=0;j<24;j=j+1)begin
             expect_min=127;
             for(k=0;k<4;k=k+1)begin
                 i=j*4+k;
                 if(z[i*7+:7]!==next_v[i][6:0])$fatal(1,"n=%d lane=%d",n,i);
                 old[i]=next_v[i];expect_min=lo(expect_min,old[i]);
             end
`ifdef CACHE_THERMO
             if(dut.gen_ii1.cache.aux.quartet[j]!==lo(expect_min,63))$fatal(1,"saturated cache %d %d",n,j);
`else
             if(dut.gen_ii1.cache.aux.quartet[j]!==expect_min[7:0])$fatal(1,"cache %d %d",n,j);
`endif
             base=lo(base,expect_min);
         end
         if(base>63 || dut.gen_ii1.m_par_w!==base[6:0])$fatal(1,"minimum %d",n);
         if(valid)done=done+1;
     end
     $display("PASS V9 cached quartet and all lanes, cycles=16384 accepted=%d",done);
     $finish;
  end
endmodule
