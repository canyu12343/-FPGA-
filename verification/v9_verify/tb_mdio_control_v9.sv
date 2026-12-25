`timescale 1ns/1ps
// Clause 22 management partner. Only bus pins and published link are observed.
// Does not emulate electrical delays, RGMII data timing or actual auto-negotiation.
module tb_mdio_control_v9;
    reg clk=0,rst=1;
    always #1 clk=~clk;
    wire mdc,link,found;
    tri1 mdio;
    reg drive=0,bit_in=1;
    assign mdio=drive ? bit_in:1'bz;
    phy_v8 dut(clk,rst,mdc,mdio,link,found);
    localparam [4:0] SELF=5;
    reg online=1,permit_delay=0,up=1,advertise=1;
    reg [31:0] pre;
    reg [1:0] start_code,op;
    reg [4:0] phy,addr;
    reg [15:0] value,data_in,page=0,config_value=16'h0421;
    integer pos=0,visits=0,tries=0,reads=0,tests=0;
    reg answer=0,verified=0;
    reg unexpected_link=0;
    always @(posedge clk) if(!rst && link && !verified)unexpected_link<=1;
    always @(posedge mdc) if(!rst) begin
        if(mdio!==1'b1 && mdio!==1'b0)$fatal(1,"MDIO contention at %0d",pos);
        if(pos<32)pre={pre[30:0],mdio};
        else if(pos<34)start_code={start_code[0],mdio};
        else if(pos<36)op={op[0],mdio};
        else if(pos<41)phy={phy[3:0],mdio};
        else if(pos<46)addr={addr[3:0],mdio};
        else if(pos==46)begin
            if(pre!==32'hffffffff || start_code!==1 || (op!==1 && op!==2))$fatal(1,"Clause 22 header");
            if(mdio!==1)$fatal(1,"TA0");
            answer=(op==2 && phy==SELF && online);
            if(op==1 && phy!=SELF)$fatal(1,"write to unknown PHY");
            case(addr)
                2: data_in=16'h001c;
                3: data_in=16'hc916;
                17: data_in=(page==16'h0d08)?config_value:16'hffff;
                1: data_in=(up && page==0)?16'h0024:16'h0000;
                10: data_in=(advertise && page==0)?16'h0800:16'h0000;
                default:data_in=16'hffff;
            endcase
        end else if(pos==47)begin
            if(mdio!==(op==1 || answer ? 1'b0 : 1'b1))$fatal(1,"TA1");
        end else begin
            value={value[14:0],mdio};
            if(pos==63)begin
                visits=visits+1;
                if(op==1 && online)begin
                    if(addr==31)begin
                        if(value!=0 && value!=16'h0d08)$fatal(1,"page id");
                        page=value;
                    end else if(addr==17 && page==16'h0d08)begin
                        if(value!==16'h0521)$fatal(1,"read-modify-write %x",value);
                        if(permit_delay)config_value=value;
                        tries=tries+1;
                    end else $fatal(1,"write register");
                end else if(answer)begin
                    reads=reads+1;
                    if(value!==data_in)$fatal(1,"read data");
                    if(addr==17 && value==16'h0521)verified=1;
                    if(addr==10)begin
                        if(!verified || page!=0)$fatal(1,"link polling before verification");
                        tests=tests+1;
                    end
                end
            end
        end
        pos=(pos+1)%64;
    end
    always @(negedge mdc)begin
        drive=answer && pos>=47;
        if(pos==47)bit_in=0;
        else if(pos>=48)bit_in=data_in[63-pos];
    end
    initial begin
        repeat(7)@(negedge clk);rst=0;
        wait(tries>=2);
        if(link || !found || verified || unexpected_link)$fatal(1,"false link while no delay readback");
        permit_delay=1;
        wait(link);repeat(64)@(negedge clk);
        if(tries<3 || unexpected_link || !verified || !found || visits<20)$fatal(1,"missing probe");
        advertise=0;wait(!link);repeat(100)@(negedge clk);
        if(!found)$fatal(1,"cable status should not hide PHY");
        up=0;advertise=1;
        wait(tests>=3);repeat(100)@(negedge clk);
        if(link)$fatal(1,"missing BMSR link");
        up=1;wait(link);repeat(90)@(negedge clk);
        online=0;wait(!found);repeat(90)@(negedge clk);
        if(link)$fatal(1,"stale link on removal");
        page=0;config_value=16'h0421;verified=0;online=1;
        wait(found && link);repeat(100)@(negedge clk);
        if(!verified || page!=0 || config_value!=16'h0521 || unexpected_link)$fatal(1,"missing reconfiguration");
        $display("PASS MDIO %0d operations, %0d writes to skew, %0d link polls, NACK, loss, no advertisement and recovery",visits,tries,tests);
        $finish;
    end
    initial #16000000 $fatal(1,"timeout at pos=%0d tests=%0d visits=%0d",pos,tests,visits);
endmodule
