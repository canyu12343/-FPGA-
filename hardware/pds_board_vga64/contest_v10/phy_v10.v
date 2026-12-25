// V10 alternative PHY for the PG200 TX-only RGMII path. Volatile MDIO only.
// RTL8211F-CG rev 1.4 tables 33, 34 and 51. Clear the two advertised EEE
// bits on MMD 7.60, verify and request a single restart on change. Require
// speed, duplex, auto-negotiation, both receivers and delay readback as in
// V9, plus PHYSR[8]=0. Address zero is broadcast and must not be written.
// Do not combine with another phy_v8 implementation.
// Compile EXACTLY ONE implementation. Reference: Realtek RTL8211F-CG rev 1.7
// sec. 8.3.18 PHYSR and sec. 8.3.20 PAGSR. Delay control follows the Linux
// RTL8211F TXCR definition. The MAC can only generate 1 Gbit/s full duplex.
// One FPGA clock domain at 27 MHz. MDC rises once per 28 clocks during a frame.
// Reads change direction before TA. Capture the second TA and all 16 data bits.
module phy_v8 #(parameter integer POLL_GAP=135000)
  (input wire clk,rst, output reg mdc, inout wire mdio, output reg link,found);
 localparam [4:0] ID1=0,ID2=1,TXPAGE=2,TXCHECK=3,TXREAD=4,TXWRITE=5,TXECHO=6,
   STD=7,STDCHECK=8,STATUS1=9,STATUS2=10,PARTNER=11,EXTPAGE=12,EXTCHECK=13,
   MODE=14,POP=15,POPCHECK=16,CONFIRM=17,
   MMD0=18,MMD1=19,MMD2=20,ADVERT=21,CLEAR_EEE=22,VERIFY_EEE=23,
   BMREAD=24,RESTART=25;
 reg [15:0] control;
 reg [1:0] attempts;
 reg restart_due;
 reg [4:0] phy,op,addr;
 wire [4:0] next_phy=(phy==5'd31)?5'd1:(phy+1'b1);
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
 wire mode_ok=read_ok && !val[8] && val[12] && val[5:2]==4'b1011 && !val[0];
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
      MMD0:begin addr=13;write=1;wr=16'h0007;end
      MMD1:begin addr=14;write=1;wr=16'h003c;end
      MMD2:begin addr=13;write=1;wr=16'h4007;end
      ADVERT,VERIFY_EEE:addr=14;
      CLEAR_EEE:begin addr=14;write=1;wr=16'h0000;end
      BMREAD:addr=0;
      RESTART:begin addr=0;write=1;wr=control|16'h0200;end
      PARTNER:addr=10;
      EXTPAGE:begin addr=31;write=1;wr=16'h0a43;end
      MODE:addr=26;
      default:addr=2;
    endcase
 end
 always @(posedge clk) begin
    if(rst)begin
       phy<=1;control<=0;attempts<=0;restart_due<=0;op<=ID1;div<=0;count<=65;mdc<=0;sr<=0;val<=0;tx_cfg<=0;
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
                 else begin phy<=next_phy;link<=0;previous<=0;found<=0;end
             ID2:if(read_ok && val==16'hc916)begin found<=1;qualified<=1;op<=TXPAGE;end
                 else begin phy<=next_phy;link<=0;previous<=0;found<=0;op<=ID1;end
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
             STDCHECK:if(std_page)op<=MMD0;
                      else begin link<=0;qualified<=0;op<=POP;end
             // No increment. Refuse writes on a missing TA, reserved bits or
             // an unknown register. A failed read cannot turn link on.
             MMD0:op<=MMD1;
             MMD1:op<=MMD2;
             MMD2:op<=ADVERT;
             ADVERT:begin
                 if(!read_ok || (val & 16'hfff9)!=0)begin
                     link<=0;qualified<=0;op<=POP;
                 end else if(val[2:1]!=0)begin
                     link<=0;qualified<=0;previous<=0;
                     if(attempts!=3)op<=CLEAR_EEE;else op<=POP;
                 end else if(restart_due)op<=BMREAD;
                 else op<=STATUS1;
             end
             CLEAR_EEE:begin
                 attempts<=attempts+1'b1;restart_due<=1;op<=VERIFY_EEE;
             end
             VERIFY_EEE:if(read_ok && val==0)op<=BMREAD;
                        else begin link<=0;qualified<=0;op<=POP;end
             BMREAD:begin
                 link<=0;qualified<=0;previous<=0;
                 if(read_ok && (val & 16'hde00)==16'h1000)begin
                     control<=val;op<=RESTART;
                 end else op<=POP;
             end
             RESTART:begin
                 restart_due<=0;idle<=POLL_GAP;op<=ID1;
             end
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
                if(qualified && bmsr_ok && previous)attempts<=0;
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
