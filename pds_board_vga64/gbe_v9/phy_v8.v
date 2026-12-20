// OSC9 negotiated-only profile. A drop-in replacement for io_v8/phy_v8.v.
// Compile EXACTLY ONE implementation. Reference: Realtek RTL8211F-CG rev 1.7
// sec. 8.3.18 PHYSR and sec. 8.3.20 PAGSR. Delay control follows the Linux
// RTL8211F TXCR definition. The MAC can only generate 1 Gbit/s full duplex.
// One FPGA clock domain at 27 MHz. MDC rises once per 28 clocks during a frame.
// Reads change direction before TA. Capture the second TA and all 16 data bits.
module phy_v8 #(parameter integer POLL_GAP=135000)
  (input wire clk,rst, output reg mdc, inout wire mdio, output reg link,found);
 localparam [4:0] ID1=0,ID2=1,TXPAGE=2,TXCHECK=3,TXREAD=4,TXWRITE=5,TXECHO=6,
   STD=7,STDCHECK=8,STATUS1=9,STATUS2=10,PARTNER=11,EXTPAGE=12,EXTCHECK=13,
   MODE=14,POP=15,POPCHECK=16,CONFIRM=17;
 reg [4:0] phy,op,addr;
 reg [3:0] div;
 reg [6:0] count;
 reg [63:0] sr;
 reg [15:0] val,tx_cfg,wr;
 reg [19:0] idle;
 reg write,ta_ok,qualified,previous;
 wire read_ok=ta_ok && val!=16'hffff;
 wire std_page=read_ok && (val[11:0]==12'h000 || val[11:0]==12'ha42);
 wire bmsr_ok=read_ok && val[5] && val[2] && !val[4];
 // PHYSR 26.12 NWay enabled, speed 10b, duplex and real-time link, no jabber.
 wire mode_ok=read_ok && val[12] && val[5:2]==4'b1011 && !val[0];
 // GBSR master/slave resolved without fault. Both receivers OK, partner 1G-FD.
 wire partner_ok=read_ok && !val[15] && val[13:11]==3'b111;
 assign mdio=(count<64 && (write || count<46)) ? sr[63] : 1'bz;
 always @* begin
    addr=2;wr=0;write=0;
    case(op)
      ID2:addr=3;
      TXPAGE:begin addr=31;write=1;wr=16'h0d08;end
      TXCHECK,STDCHECK,EXTCHECK,POPCHECK:addr=31;
      TXREAD,TXECHO:addr=17;
      TXWRITE:begin addr=17;write=1;wr=tx_cfg|16'h0100;end
      STD,POP:begin addr=31;write=1;wr=0;end
      STATUS1,STATUS2,CONFIRM:addr=1;
      PARTNER:addr=10;
      EXTPAGE:begin addr=31;write=1;wr=16'h0a43;end
      MODE:addr=26;
      default:addr=2;
    endcase
 end
 always @(posedge clk) begin
    if(rst)begin
       phy<=0;op<=ID1;div<=0;count<=65;mdc<=0;sr<=0;val<=0;tx_cfg<=0;
       idle<=0;ta_ok<=0;link<=0;found<=0;qualified<=0;previous<=0;
    end else if(idle!=0) idle<=idle-1'b1;
    else if(div!=0) div<=div-1'b1;
    else begin
       div<=13;
       if(count==65)begin
          count<=0;sr<={32'hffffffff,2'b01,write?2'b01:2'b10,phy,addr,2'b10,wr};
          ta_ok<=0;
       end else if(count==64)begin
          count<=65;
          case(op)
             ID1:if(read_ok && val==16'h001c)op<=ID2;
                 else begin phy<=phy+1'b1;link<=0;previous<=0;found<=0;end
             ID2:if(read_ok && val==16'hc916)begin found<=1;qualified<=1;op<=TXPAGE;end
                 else begin phy<=phy+1'b1;link<=0;previous<=0;found<=0;op<=ID1;end
             TXPAGE:op<=TXCHECK;
             TXCHECK:if(read_ok && val[11:0]==12'hd08)op<=TXREAD;
                     else begin link<=0;qualified<=0;op<=POP;end
             TXREAD:if(read_ok)begin
                        tx_cfg<=val;
                        if(val[8])op<=STD;
                        else begin link<=0;previous<=0;op<=TXWRITE;end
                    end else begin link<=0;qualified<=0;op<=POP;end
             TXWRITE:op<=TXECHO;
             TXECHO:if(read_ok && val[8])op<=STD;
                    else begin link<=0;qualified<=0;op<=POP;end
             STD:op<=STDCHECK;
             STDCHECK:if(std_page)op<=STATUS1;
                      else begin link<=0;qualified<=0;op<=POP;end
             // First read also clears a latched loss of carrier. Require another
             // clean poll after any loss. Never treat a missing TA as a clear.
             STATUS1,STATUS2:begin
                if(!bmsr_ok)begin link<=0;qualified<=0;end
                op<=(op==STATUS1)?STATUS2:PARTNER;
             end
             PARTNER:begin
                if(!partner_ok)begin link<=0;qualified<=0;end
                op<=EXTPAGE;
             end
             EXTPAGE:op<=EXTCHECK;
             EXTCHECK:if(read_ok && val[11:0]==12'ha43)op<=MODE;
                      else begin link<=0;qualified<=0;op<=POP;end
             MODE:begin
                if(!mode_ok)begin link<=0;qualified<=0;end
                op<=POP;
             end
             POP:op<=POPCHECK;
             POPCHECK:if(std_page)op<=CONFIRM;
                      else begin
                         // Lost page restore and lost TA may coincide. Do not
                         // scan for IEEE IDs while a vendor page is selected.
                         // Keep polling the address of the identified on-board
                         // PHY. Write only if it is on a page we selected.
                         link<=0;previous<=0;qualified<=0;idle<=POLL_GAP;
                         if(!read_ok)found<=0;
                         if(read_ok && (val[11:0]==12'ha43 || val[11:0]==12'hd08))
                             op<=POP;
                         else op<=POPCHECK;
                      end
             CONFIRM:begin
                link<=qualified && bmsr_ok && previous;
                previous<=qualified && bmsr_ok;
                idle<=POLL_GAP;op<=ID1;
             end
             default:begin link<=0;previous<=0;qualified<=0;found<=0;op<=ID1;end
          endcase
       end else if(!mdc)begin
          mdc<=1;
          if(count==47)ta_ok<=!mdio;
          if(count>=48)val<={val[14:0],mdio};
       end else begin
          mdc<=0;count<=count+1'b1;sr<={sr[62:0],1'b1};
       end
    end
 end
endmodule
