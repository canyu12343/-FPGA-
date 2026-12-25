`timescale 1ns/1ps
module tb_latency_slots_v9;
    reg clk=0, rst=1, rx=1, sample=0, committed=0;
    reg [63:0] now_tick=0;
    reg [31:0] fid=0, stamp=0;
    wire tx;
    reg [7:0] bytes[0:16*10-1];
    integer accepted=0,expected=0;
    reg [31:0] got[0:15];
    latency_uart_v9 dut(clk,rst,rx,tx,sample,160'h39a5,committed,fid,stamp,now_tick);
    always #1 clk=~clk;
    always @(posedge clk) if(!rst)begin
        now_tick<=now_tick+1'b1;
        if(dut.valid)begin
            got[accepted]=dut.payload[31:0];
            accepted=accepted+1;
        end
    end
    task wait_n(input integer n);begin repeat(n)@(negedge clk);end endtask
    task frame(input [31:0] id,input [31:0] t);begin
        fid=id;stamp=t;committed=1;wait_n(1);committed=0;
    end endtask
    task request(input integer which,input integer accept,input [31:0] id);
        integer j,k;
        reg [7:0] ch;
        begin
            for(j=0;j<16;j=j+1)begin
                ch=bytes[which*16+j];
                rx=0;wait_n(29);
                for(k=0;k<8;k=k+1)begin rx=ch[k];wait_n(29);end
                rx=1;wait_n(58);
            end
            expected=expected+accept;
            if(expected!=accepted || (accept && got[accepted-1]!==id))
                $fatal(1,"request %0d id=%h expected count %0d got %0d",which,id,expected,accepted);
        end
    endtask
    initial begin
        $readmemh("slot.hex",bytes);
        wait_n(8);rst=0;
        // Same low timestamp after ~159 seconds must not resurrect the token.
        now_tick=64'h0000000100008000;
        frame(32'd4,32'h00007000);
        now_tick=64'h0000000200008000;
        request(0,0,4);
        // A start captured just before the low wrap is still fresh.
        frame(5,32'hfffff000);
        request(1,1,5);
        request(1,0,5);
        // A forward timestamp and an old-at-commit timestamp remain inadmissible.
        frame(6,32'h0000f000);
        now_tick=64'h0000000200010000;
        request(2,0,6);
        frame(7,32'hff000000);
        now_tick=64'h00000002ff001000;
        request(3,0,7);
        // All four banks hold independent records. Queue two legacy packets and
        // back-to-back requests. A full TX queue must never consume a ticket.
        now_tick=64'h0000000300100000;
        frame(8,32'h000f8000);frame(9,32'h000f9000);
        frame(10,32'h000fa000);frame(11,32'h000fb000);
        sample=1;wait_n(1);sample=0;
        request(4,1,8);
        sample=1;wait_n(1);sample=0;
        request(5,0,9);
        request(6,1,10);
        wait_n(18000);
        request(5,1,9);wait_n(9000);
        request(7,1,11);wait_n(9000);
        // Simultaneous eviction has priority over the old request.
        frame(12,32'h000fc000);
        fork
            request(8,0,12);
            begin
                wait (dut.checked===1'b1);
                @(negedge clk);frame(16,32'h000fd000);
            end
        join
        request(9,1,16);
        if(accepted!=6)$fatal(1,"ticket count");
        $display("PASS slots, full epoch wrap, stale at commit, busy retry and atomic eviction");
        $finish;
    end
    initial #600000 $fatal(1,"timeout");
endmodule
