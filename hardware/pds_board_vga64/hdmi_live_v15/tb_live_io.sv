// Decode the actual serial wire at 27 MHz / 234, with status changing
// during transmission. The Python test independently checks packet contents.
module tb_live_io;
    reg clk=0, rst=1;
    always #1 clk=~clk;
    reg flip=0;
    reg [5:0] step=0;
    reg [2:0] fault=0;
    reg [7:0] echo_value=0, value=0;
    reg [15:0] total=0;
    wire tx;
    live_report #(.PERIOD(60000)) uut(clk,rst,flip,step,fault,echo_value,value,total,
        flip,flip,8'hfe,8'h00,tx);
    live_edge edge_test();
    reg rx=1;
    wire [1:0] request;
    live_mode mode_test(clk,rst,rx,request);
    task send(input [7:0] oct);
        integer i;
        begin
            rx=0;repeat(234) @(negedge clk);
            for(i=0;i<8;i=i+1) begin rx=oct[i];repeat(234) @(negedge clk);end
            rx=1;repeat(468) @(negedge clk);
        end
    endtask
    task setmode(input [1:0] m,input valid);
        reg [7:0] c;
        begin
            c=8'h70+m;
            send(8'ha5);send(8'h5a);send(c);send(valid ? ~c : c);
            repeat(32) @(negedge clk);
        end
    endtask
    initial begin
        wait(!rst);repeat(12) @(negedge clk);
        setmode(1,0);if(request!==0) $fatal(1,"bad command accepted");
        setmode(2,1);if(request!==2) $fatal(1,"command 2");
        setmode(1,1);if(request!==1) $fatal(1,"command 1");
        setmode(3,1);if(request!==3) $fatal(1,"command 3");
        setmode(0,1);if(request!==0) $fatal(1,"command 0");
        $display("PASS serial command, four modes and invalid complement");
    end
    integer j,k,b;
    reg [7:0] v;
    reg [151:0] capture;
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
        repeat(60000) @(negedge clk);
        value=8'h3c; total=16'h0200;
        repeat(60000) @(negedge clk);
        fault=1;
    end
    initial begin
        wait(!rst);
        for (j=0;j<4;j=j+1) begin
            capture=0;
            for (b=0;b<19;b=b+1) begin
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
                capture={capture[143:0],v};
            end
            $display("FRAME %038x",capture);
        end
        $display("PASS UART");
        $finish;
    end
endmodule

// Build with the installed PDS GTP_ODDR_E1.v simulation model.
// Supply the deasserted global reset expected by that model.
module GRS_INST;
    wire GRSNET = 1'b1;
endmodule

module live_edge;
    reg pix=0;
    reg [26:0] pixels=0;
    reg [26:0] previous=0;
    wire [26:0] pads;
    wire pin;
    integer k;
    wire alt_pin;
    wire [26:0] alternate;
    reg [26:0] older=0;
    live_pads uut(pix,1'b0,pixels,pin,pads);
    live_pads other(pix,1'b1,pixels,alt_pin,alternate);
    initial begin
        for (k=0;k<600;k=k+1) begin
            pixels=k<28 ? (27'd1<<k) : $random;
            #4; pix=1;
            #2; if (k>1 && (pin!==0 || pads!==previous))
                $fatal(1,"data launch mismatch %0d %h %h",k,pads,previous);
            if(k>3 && (alt_pin!==0 || alternate!==older)) $fatal(1,"alternate first half");
            #3; pix=0;
            #2; if (k>1 && (pin!==1 || pads!==previous))
                $fatal(1,"rising edge mismatch %0d %h %h",k,pads,previous);
            if(k>3 && (alt_pin!==1 || alternate!==previous)) $fatal(1,"alternate second half");
            older=previous;previous=pixels;
        end
        $display("PASS ODDR clock polarity, 27 pins and both data halves");
    end
endmodule
