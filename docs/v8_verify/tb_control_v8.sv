module tb_control_v8;
 reg clk=0,rst=1;
 always #1 clk=!clk;
 wire ready,fault,badready,badfault,link,found,mdc;
 tri1 scl,sda,bscl,bsda,mdio;
 ms7210_v8 #(.Q(2),.SETTLE(6)) hd(clk,rst,scl,sda,ready,fault);
 ms7210_v8 #(.Q(2),.SETTLE(6)) noack(clk,rst,bscl,bsda,badready,badfault);
 integer writes,bc=0;
 reg ack=0,active=0;
 reg [31:0] word;
 wire [23:0] expected;
 ms7210_rom_v8 gold(writes[5:0],expected);
 assign sda=ack?1'b0:1'bz;
 always @(negedge sda) if(scl && !rst)begin active=1;bc=0;word=0;end
 always @(posedge scl) if(active && !rst)begin
    if(bc%9!=8 && bc<36)word={word[30:0],sda};
    bc=bc+1;
 end
 always @(negedge scl) if(active)ack=(bc%9==8);
 always @(posedge sda) if(scl && active)begin
    if(bc!=37 || word!=={8'hb2,expected[15:8],expected[23:16],expected[7:0]})
      $fatal(1,"hdmi wire cmd %d bits=%d data=%x",writes,bc,word);
    writes=writes+1;active=0;
 end
 phy_v8 phy(clk,rst,mdc,mdio,link,found);
 reg [15:0] config17=16'h0042, page=0, source;
 reg [63:0] stream=0;
 reg [4:0] adr,regno;
 reg rd;
 integer n=0;
 reg drive=0,bit_out;
 assign mdio=drive?bit_out:1'bz;
 always @(posedge mdc) if(!rst) begin
    stream={stream[62:0],mdio};n=n+1;
    if(n==46) begin
       if(stream[45:14]!==32'hffffffff || stream[13:12]!=1)$fatal(1,"bad preamble");
       adr=stream[9:5];regno=stream[4:0];rd=stream[11:10]==2;
       case(regno)
          2:source=16'h001c;
          3:source=16'hc916;
          17:source=page==16'h0d08 ? config17:16'hffff;
          1:source=16'h0024;
          10:source=16'h0800;
          default:source=16'hffff;
       endcase
    end
    if(n==64)begin
       if(!rd)begin
          if(adr!=3 || stream[17:16]!=2)$fatal(1,"MDIO unexpected write");
          if(regno==31)page=stream[15:0];
          else if(regno==17 && page==16'h0d08)config17=stream[15:0];
          else $fatal(1,"wrong page");
       end
       n=0;
    end
 end
 always @(negedge mdc) begin
   drive=adr==3 && rd && n>=47;
   bit_out=n==47?0:source[63-n];
 end
 initial begin
   writes=0; repeat(6) @(negedge clk);rst=0;
   wait(link && ready && badfault);@(negedge clk);
   if(fault || badready || writes!=49 || config17!=16'h0142 || page!=0 || !found)$fatal(1,"control");
   $display("PASS MS7210 49 writes, missing ACK fault, RTL8211F scan + TX delay + gigabit");
   $finish;
 end
 initial #200000 $fatal(1,"timeout state %d, writes=%d ready=%b fault=%b link=%b op=%d",hd.state,writes,ready,fault,link,phy.op);
endmodule
