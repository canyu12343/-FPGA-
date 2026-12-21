// Pin-level peer adapted from the V9 regression, plus EEE and write safety.
`timescale 1ns/1ps
module tb_phy_guard_v10;
 reg clk=0,rst=1;
 always #18.5185 clk=~clk;
 tri1 mdio;
 wire mdc,link,found;
`ifdef PRODUCTION
 phy_v8 dut(clk,rst,mdc,mdio,link,found);
`else
 phy_v8 #(.POLL_GAP(128)) dut(clk,rst,mdc,mdio,link,found);
`endif
 localparam [4:0] PHY=5'd3;
 reg [15:0] advertisement=16'h0006, ctrl=16'h1140;
 reg [1:0] phase=0;
 reg bad_mmd=0,read_fail=0,no_change=0;
 integer restarts=0,clear_writes=0;
 reg [15:0] page=0,txcfg=16'h0204,bmsr=16'h0024,gbsr=16'h3800;
 reg [15:0] status=16'h101c; // AN enabled, 100M, full, link
 reg absent=0,stuck_delay=0,no_ack=0,ignore_ext=0,flipid=0;
 reg [63:0] bits=0;
 integer n=0,writes=0,reads=0,txwrites=0,polls=0,errors=0;
 reg [4:0] addr,port;
 reg rd,answer;
 reg [15:0] data;
 reg drive=0,value=1;
 assign mdio=drive?value:1'bz;
 reg no_restore=0;
 integer mdc_cycles=0,clk_index=0,last_index=-1,last_index2;
 always @(posedge clk)clk_index=clk_index+1;
 always @(posedge mdc) if (!rst) begin
    if(last_index>0 && n!=0 && clk_index-last_index!=28)$fatal(1,"bad MDC period");
    last_index=clk_index;
    mdc_cycles=mdc_cycles+1;
    if(mdio!==1'b0 && mdio!==1'b1)$fatal(1,"contended MDIO");
    bits={bits[62:0],mdio};
    if(n==45)begin
       if(bits[45:12]!=={32'hffffffff,2'b01} ||
          !(bits[11:10]===2'b01 || bits[11:10]===2'b10))$fatal(1,"header %x",bits);
       addr=bits[4:0];port=bits[9:5];rd=bits[11];
       answer=rd && port==PHY && !absent && !(no_ack && addr==26)
              && !(no_restore && addr==31 && page==16'h0a43);
       data=16'hffff;
       if(addr==31)data=page==0 ? 16'h0a42:page;
       else if(page==0)begin
          case(addr)
             2:data=16'h001c;
             3:data=flipid?16'hc915:16'hc916;
             1:data=bmsr;
             0:data=ctrl;
             14:begin
                if(answer && phase!=3)$fatal(1,"MMD addressing");
                if(read_fail)answer=0;
                data=bad_mmd ? 16'h0806:advertisement;
             end
             10:data=gbsr;
             default:data=16'hffff;
          endcase
       end else if(page==16'h0d08 && addr==17)data=txcfg;
       else if(page==16'h0a43 && addr==26)data=status;
    end
    if(n==63)begin
       if(!rd)begin
          if(bits[17:16]!==2'b10 || port!=PHY)$fatal(1,"write to unrelated addr or bad TA");
          writes=writes+1;
          if(!absent)begin
             if(addr==31)begin
                if(bits[15:0]!=0 && bits[15:0]!=16'h0a43 && bits[15:0]!=16'h0d08)$fatal(1,"page");
                if((!ignore_ext || !bits[15:0]) && !(no_restore && page==16'h0a43 && !bits[15:0]))
                    page=bits[15:0];
             end else if(addr==17 && page==16'h0d08)begin
                if(bits[15:0]!=(txcfg|16'h0100))$fatal(1,"TXDLY clobbered other bits");
                txwrites=txwrites+1;
                if(!stuck_delay)txcfg=bits[15:0];
             end else if(addr==13 && page==0 && bits[15:0]==7)phase=1;
             else if(addr==14 && page==0 && phase==1 && bits[15:0]==60)phase=2;
             else if(addr==13 && page==0 && phase==2 && bits[15:0]==16'h4007)phase=3;
             else if(addr==14 && page==0 && phase==3 && bits[15:0]==0)begin
                if(!advertisement || read_fail || bad_mmd)$fatal(1,"spurious EEE clear");
                if(!no_change)advertisement=0;
                clear_writes=clear_writes+1;
             end else if(addr==0 && page==0 && bits[15:0]==16'h1340)begin
                if(advertisement!=0 || ctrl!=16'h1140)$fatal(1,"unexpected restart");
                restarts=restarts+1;
             end else $fatal(1,"write to unexpected register");
          end
       end else if(answer) begin
          if(bits[16:0]!=={1'b0,data})$fatal(1,"bad readback");
          if(addr==26 && page==16'h0a43)polls=polls+1;
          reads=reads+1;
       end
    end
    n=(n+1)%64;
 end
 always @(negedge mdc)begin
    drive=0;
    if(!rst && n>=47 && answer)begin
       drive=1;value=n==47 ? 1'b0:data[63-n];
    end
 end
 task automatic never_up(input integer cycles);
    integer i;
    begin
       for(i=0;i<cycles;i=i+1)begin
          @(negedge clk);
          if(link!==1'b0)$fatal(1,"unexpected up status=%x %x",status,bmsr);
       end
    end
 endtask
 task automatic reach(input reg want,input integer cycles);
    integer i;
    begin
       i=0;
       while(link!==want && i<cycles)begin @(negedge clk); i=i+1; end
       if(link!==want)$fatal(1,"timeout want=%d status=%x page=%x",want,status,page);
       if(want && (!found || page!=0 || !txcfg[8]))$fatal(1,"incomplete handshake");
    end
 endtask
 task automatic invalid_status(input [15:0] bad);
    begin status=bad;reach(0,85000);never_up(95000);
       status=16'h102c;reach(1,160000);end
 endtask
 initial begin
    repeat(20)@(negedge clk);rst=0;
`ifdef PRODUCTION
    never_up(335000);
    status=16'h102c;
    reach(1,430000);
    if(polls<3 || txwrites!=1)$fatal(1,"two-sample gate");
    status=16'h101c;
    last_index2=clk_index;
    reach(0,190000);
    $display("PASS production fail-close cycles=%0d mdc=%0d",clk_index-last_index2,mdc_cycles);
`else
    never_up(175000);
    if(restarts!=1 || clear_writes!=1 || advertisement!=0)$fatal(1,"EEE mismatch");
    if(!found || polls<2 || txwrites!=1)$fatal(1,"no monitored device or repeated delay write");
    status=16'h102c;reach(1,155000);
    invalid_status(16'h312e); // measured EEE negotiation must suppress TX
    status=16'h302e;gbsr=16'h0800;reach(0,95000);never_up(110000);
    gbsr=16'h3800;reach(1,165000);
    bad_mmd=1;reach(0,95000);never_up(92000);bad_mmd=0;reach(1,180000);
    read_fail=1;reach(0,95000);never_up(95000);read_fail=0;reach(1,180000);
    invalid_status(16'h1024); // half duplex
    invalid_status(16'h1028); // link down
    invalid_status(16'h100c); // 10M
    invalid_status(16'h101c); // 100M despite partner advert
    invalid_status(16'h103c); // reserved
    invalid_status(16'h002c); // AN off
    invalid_status(16'hffff);
    invalid_status(16'h102d); // jabber
    bmsr=16'h0004;reach(0,85000);never_up(85000);bmsr=16'h0024;reach(1,160000);
    gbsr=16'h3000;reach(0,85000);never_up(85000);gbsr=16'h3800;reach(1,160000);
    gbsr=16'hb800;reach(0,85000);never_up(85000);gbsr=16'h3800;reach(1,160000);
    gbsr=16'h2800;reach(0,85000);never_up(85000);gbsr=16'h3800;reach(1,160000);
    no_ack=1;reach(0,85000);never_up(100000);no_ack=0;reach(1,220000);
    no_restore=1;reach(0,85000);never_up(100000);
    if(page!=16'h0a43)$fatal(1,"lost restore injection missed");
    no_restore=0;reach(1,220000);
    ignore_ext=1;reach(0,85000);never_up(100000);ignore_ext=0;reach(1,220000);
    stuck_delay=1;txcfg=16'h0204;reach(0,85000);never_up(110000);
    stuck_delay=0;reach(1,170000);
    absent=1;page=0;txcfg=16'h0204;reach(0,85000);never_up(120000);
    absent=0;flipid=1;never_up(145000);flipid=0;reach(1,200000);
    if(!txcfg[8] || polls<25)$fatal(1,"no reconnection");
    if(restarts!=1 || clear_writes!=1)$fatal(1,"restart loop");
    advertisement=6;ctrl=16'h0140;reach(0,100000);never_up(135000);
    if(restarts!=1 || clear_writes!=2)$fatal(1,"BMCR guard");
    ctrl=16'h1140;reach(1,195000);
    if(restarts!=2)$fatal(1,"restart recovery");
    no_change=1;advertisement=6;reach(0,98000);never_up(270000);
    if(clear_writes!=5 || restarts!=2)$fatal(1,"unbounded writes");
    $display("PASS phy_negotiated addr=%0d PHYSR=%0d reads=%0d writes=%0d delay_writes=%0d",PHY,polls,reads,writes,txwrites);
`endif
    $finish;
 end
endmodule
