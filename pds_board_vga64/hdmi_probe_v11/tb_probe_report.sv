// Decode the actual serial wire at 27 MHz / 234, with status changing
// during transmission. The Python test independently checks packet contents.
module tb_probe_report;
    reg clk=0, rst=1;
    always #1 clk=~clk;
    reg flip=0;
    reg [5:0] step=0;
    reg [2:0] fault=0;
    reg [7:0] echo_value=0, value=0;
    reg [15:0] total=0;
    wire tx;
    probe_report #(.FULL(1),.PERIOD(45000)) uut(clk,rst,flip,step,fault,echo_value,value,total,tx);
    integer j,k,b;
    reg [7:0] v;
    initial begin #650000; $fatal(1,"UART timeout"); end
    initial begin
        repeat (10) @(negedge clk); rst=0;
        repeat(500) @(negedge clk);
        forever begin
            flip=~flip;
            repeat(3000) @(negedge clk);
        end
    end
    initial begin
        wait(!rst);
        repeat(10000) @(negedge clk);
        step=51; echo_value=8'h5a; value=8'hc3; total=16'h01ff;
        repeat(45000) @(negedge clk);
        value=8'h3c; total=16'h0200;
        repeat(45000) @(negedge clk);
        fault=1;
    end
    initial begin
        wait(!rst);
        for (j=0;j<4;j=j+1) begin
            $write("FRAME ");
            for (b=0;b<14;b=b+1) begin
                @(negedge tx); repeat (117) @(negedge clk);
                if (tx!==0) $fatal(1,"missing start");
                for (k=0;k<8;k=k+1) begin
                    repeat(234) @(negedge clk);
                    v[k]=tx;
                end
                repeat(234) @(negedge clk);
                if (tx!==1) $fatal(1,"bad stop 1");
                repeat(234) @(negedge clk);
                if (tx!==1) $fatal(1,"bad stop 2");
                $write("%02x",v);
            end
            $display("");
        end
        $display("PASS UART");
        $finish;
    end
endmodule
