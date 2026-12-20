// IEEE 802.3 clause 22. Scan all addresses for RTL8211F. Configure the
// 2 ns TX input skew in the PHY only. Check link AND partner gigabit full.
module phy_v8(input clk,rst,output reg mdc,inout mdio,output reg link,output reg found);
 reg [3:0] div;
 reg [4:0] phy;
 reg [3:0] op;
 reg [6:0] count;
 reg [63:0] sr;
 reg [15:0] val,tx_cfg;
 reg ta_ok,delay_ok,status_ok;
 reg [19:0] idle;
 reg [4:0] addr;
 reg [15:0] wr;
 reg write;
 always @* begin
   addr=2;wr=0;write=0;
   case(op)
     0:addr=2;
     1:addr=3;
     2:begin addr=31;write=1;wr=16'h0d08;end
     3,5:addr=17;
     4:begin addr=17;write=1;wr=tx_cfg|16'h0100;end
     6:begin addr=31;write=1;wr=0;end
     7:addr=1;
     8:addr=10;
     default:addr=2;
   endcase
 end
 assign mdio=(count<64 && (write || count<46)) ? sr[63] : 1'bz;
 always @(posedge clk) begin
    if(rst) begin
       mdc<=0;div<=0;phy<=0;op<=0;count<=65;link<=0;found<=0;
       sr<=0;val<=0;ta_ok<=0;idle<=0;delay_ok<=0;status_ok<=0;tx_cfg<=0;
    end else if(idle!=0) idle<=idle-1'b1;
    else if(div!=0) div<=div-1'b1;
    else begin
       div<=13;
       if(count==65) begin
          count<=0;sr<={32'hffffffff,2'b01,write?2'b01:2'b10,phy,addr,2'b10,wr};
          ta_ok<=0;
       end else if(count==64) begin
          count<=65;
          case(op)
           0: if(ta_ok && val==16'h001c) op<=1; else phy<=phy+1'b1;
           1: if(ta_ok && val==16'hc916) begin found<=1;op<=2;end
              else begin phy<=phy+1'b1;op<=0;end
           2: op<=3;
           3: if(ta_ok && val!=16'hffff) begin tx_cfg<=val;op<=4;end
              else begin delay_ok<=0;op<=6;end
           4: op<=5;
           5: begin delay_ok<=ta_ok && val[8] && val!=16'hffff;op<=6;end
           6: op<=delay_ok ? 7 : 0;
           7: begin status_ok<=ta_ok && val[5] && val[2] && val!=16'hffff;op<=8;end
           8: begin
             link<=status_ok && ta_ok && val[11] && val!=16'hffff;
             idle<=20'd800000;op<=7;
             if(!ta_ok || val==16'hffff) begin op<=0;found<=0;end
           end
           default:begin op<=0; link<=0;end
          endcase
       end else if(!mdc) begin
          mdc<=1;
          if(count==47) ta_ok<=!mdio;
          if(count>=48) val<={val[14:0],mdio};
       end else begin
          mdc<=0;count<=count+1'b1;sr<={sr[62:0],1'b1};
       end
    end
 end
endmodule
