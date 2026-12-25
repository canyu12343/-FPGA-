// Responder uses only the two bus wires. No hierarchical state injection.
module tb_probe_bus;
    reg clk=0, rst=1, pull_d=0, pull_c=0;
    always #5 clk=~clk;
    tri1 scl,sda;
    assign sda=pull_d ? 1'b0 : 1'bz;
    assign scl=pull_c ? 1'b0 : 1'bz;
    wire ready;
    wire [5:0] step;
    wire [2:0] fault;
    wire [7:0] echo_value,status;
    wire [15:0] samples;
    probe_control #(.Q(5), .STRETCH(22), .RESET_LENGTH(24), .SETTLE(160), .POLL(125)) uut(
        clk,rst,scl,sda,ready,step,fault,echo_value,status,samples);
    reg [5:0] idx;
    wire [23:0] cmd;
    ms7210_rom_v8 rom(idx,cmd);
    task automatic begin_msg;
        begin
            @(negedge sda);
            if (scl!==1 || ready!==1) $fatal(1,"bad START");
            @(negedge scl);
        end
    endtask
    task automatic expect_byte(input [7:0] value, input integer acknowledge);
        integer i;
        reg [7:0] observed;
        begin
            for (i=7;i>=0;i=i-1) begin
                @(posedge scl); observed[i]=sda;
                @(negedge scl);
            end
            if (observed!==value) $fatal(1,"expected %02x actual %02x step %d",value,observed,step);
            pull_d=acknowledge;
            @(posedge scl);
            @(negedge scl);
            pull_d=0;
        end
    endtask
    task automatic end_msg;
        begin
            @(posedge scl);
            if (sda!==0) $fatal(1,"bad STOP setup");
            @(posedge sda);
            if (scl!==1) $fatal(1,"bad STOP");
        end
    endtask
    task automatic reg_write(input [15:0] address, input [7:0] payload);
        begin
            begin_msg();
            expect_byte(8'hb2,1);
            expect_byte(address[7:0],1);
            expect_byte(address[15:8],1);
            expect_byte(payload,1);
            end_msg();
        end
    endtask
    task automatic reg_read(input [15:0] address, input [7:0] payload);
        integer i;
        begin
            begin_msg();
            expect_byte(8'hb2,1);
            expect_byte(address[7:0],1);
            expect_byte(address[15:8],1);
            begin_msg();
            expect_byte(8'hb3,1);
            for (i=7;i>=0;i=i-1) begin
                pull_d=~payload[i];
                @(posedge scl);
                @(negedge scl);
            end
            pull_d=0;
            @(posedge scl);
            if (sda!==1) $fatal(1,"final read must terminate with NACK");
            @(negedge scl);
            end_msg();
        end
    endtask
    task automatic restart;
        begin
            @(negedge clk); rst=1; repeat(6) @(negedge clk); rst=0;
            if (fault!==0 || step!==0 || samples!==0 || ready!==0) $fatal(1,"bad reset");
        end
    endtask
    task automatic failure(input [2:0] code, input [5:0] expected_step);
        begin
            wait(fault!=0);
            repeat(1200) @(posedge clk);
            if (fault!==code || step!==expected_step || samples!==0 || sda!==1)
                $fatal(1,"fault %d step %d expected %d step %d",fault,step,code,expected_step);
        end
    endtask
    integer j;
    time last_stop;
    initial begin #6000000; $fatal(1,"timeout"); end
    initial begin
        restart();
        pull_c=1; failure(2,0); pull_c=0;
        restart();
        begin_msg(); expect_byte(8'hb2,0); end_msg(); failure(1,0);
        restart();
        reg_write(3,8'h5a); reg_read(3,8'ha5); failure(4,1);
        if (echo_value!==8'ha5) $fatal(1,"missing echo evidence");
        restart();
        reg_write(3,8'h5a); reg_read(3,8'h5a);
        begin_msg(); expect_byte(8'hb2,1); expect_byte(8'h81,1);
        expect_byte(8'h12,1); expect_byte(8'h04,0); end_msg(); failure(1,2);
        restart();
        fork
            begin
                @(negedge scl); pull_c=1;
                repeat (32) @(negedge clk);
                pull_c=0;
            end
            reg_write(3,8'h5a);
        join
        reg_read(3,8'h5a);
        for (j=0;j<49;j=j+1) begin
            idx=j; #1;
            reg_write(cmd[23:8],cmd[7:0]);
            if (j==18) begin
                last_stop=$time;
                repeat (155) @(posedge clk);
                if (sda!==1 || scl!==1) $fatal(1,"missing pause after write 18");
            end
            if (j==19 && ($time-last_stop)<8750) $fatal(1,"short settle");
        end
        reg_read(16'h0502,8'hc3);
        wait(samples==1);
        if (status!==8'hc3 || fault!==0) $fatal(1,"first poll");
        reg_read(16'h0502,8'h3c);
        wait(samples==2);
        if (status!==8'h3c || step!==51 || echo_value!==8'h5a || fault!==0)
            $fatal(1,"second poll");
        begin_msg(); expect_byte(8'hb2,0); end_msg(); wait(fault!=0);
        if (step!==51 || fault!==1 || samples!==2 || status!==8'h3c)
            $fatal(1,"poll failure destroyed previous evidence");
        $display("PASS MS7210 bus, stretching, timeout, address/data NACK, echo, script, poll and fault retention");
        $finish;
    end
endmodule
