`timescale 1ns/1ps
// Transaction observer at the actual open-drain pins. No internal DUT state.
module tb_hdmi_control_v9;
    reg clk=0,rst=1;
    always #1 clk=~clk;
    tri1 scl,sda;
    reg ack=0,stretch=0;
    assign sda=ack ? 1'b0:1'bz;
    assign scl=stretch ? 1'b0:1'bz;
    wire ready,fault;
    ms7210_v8 #(.Q(4),.SETTLE(17)) dut(clk,rst,scl,sda,ready,fault);
    reg started=0,negative=0,failed=0,permanent=0,inject=0;
    reg [31:0] expect_word[0:48];
    reg [7:0] byte_data;
    integer idx=0,bitno=0,oct=0,nack_count=0,transactions=0,starts=0;
    always @(negedge sda) if(scl===1 && !rst)begin
        if(started)$fatal(1,"repeated START during a write");
        started=1;bitno=0;oct=0;negative=0;starts=starts+1;
    end
    always @(posedge sda) if(scl===1 && !rst && started)begin
        started=0;
        if(negative)begin
            if(oct>4 || oct==0)$fatal(1,"NACK framing");
            idx=0;nack_count=nack_count+1;failed=1;
        end else begin
            if(oct!=4)$fatal(1,"short command %0d",oct);
            transactions=transactions+1;
            idx=idx+1;
        end
    end
    always @(posedge scl)if(started && !rst)begin
        if(bitno<8)begin
            byte_data={byte_data[6:0],sda};
            bitno=bitno+1;
        end else begin
            if(idx>48 || oct>3 || byte_data!==expect_word[idx][31-8*oct-:8])
                $fatal(1,"byte order idx=%0d oct=%0d got=%02x want=%08x",idx,oct,byte_data,expect_word[idx]);
            if(sda!==negative)$fatal(1,"ACK bus value");
            bitno=0;oct=oct+1;
        end
    end
    always @(negedge scl)begin
        if(!rst && started && bitno==8)begin
            if(negative)$fatal(1,"transmission after NACK");
            negative=permanent || (inject && !failed && idx==3 && oct==2);
            ack=!negative;
        end else ack=0;
    end
    task fresh(input a,b,c);begin
        rst=1;repeat(8)@(negedge clk);
        started=0;idx=0;oct=0;bitno=0;transactions=0;starts=0;nack_count=0;
        inject=a;failed=0;permanent=b;negative=0;stretch=c;ack=0;
        rst=0;
    end endtask
    task settle;begin
        wait(ready || fault);repeat(4)@(negedge clk);
        if(started || ack || sda!==1 || (!stretch && scl!==1))$fatal(1,"bus not released");
    end endtask
    initial begin
        $readmemh("vendor.hex",expect_word);
        fresh(0,0,0);
        // Stretch an early bit while SCL is already low.
        wait(starts==1 && bitno==4);@(negedge scl);@(negedge clk);stretch=1;
        repeat(40)@(negedge clk);stretch=0;
        settle();
        if(!ready || fault || starts!=49 || transactions!=49 || idx!=49)$fatal(1,"normal");
        fresh(1,0,0);settle();
        if(!ready || fault || nack_count!=1 || transactions!=52 || idx!=49 || starts!=53)$fatal(1,"retry");
        fresh(0,1,0);settle();
        if(ready || !fault || nack_count!=4 || transactions!=0 || starts!=4)$fatal(1,"permanent NACK");
        fresh(0,0,1);settle();
        if(ready || !fault || starts!=0)$fatal(1,"stuck clock");
        fresh(0,0,0);settle();
        if(!ready || fault || idx!=49)$fatal(1,"recovery");
        $display("PASS HDMI 49 vendor writes in order, clock stretch, restart, repeated NACK, stuck clock and fresh reset");
        $finish;
    end
    initial #1200000 $fatal(1,"watchdog");
endmodule
