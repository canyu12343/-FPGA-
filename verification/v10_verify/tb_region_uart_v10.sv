// Wire test. Observe actual TX transitions, never internals of the serializer.
module tb_region_uart_v10;
    parameter [15:0] EPOCH=16'd89;
    reg clk=0,rst=1,sample=0,begin_frame=0,cancel=0,commit=0,valid=0,rx=1;
    reg [31:0] fid=0;
    reg [63:0] now_tick=0;
    reg [3:0] flags=0;
    always #5 clk=!clk;
    always @(posedge clk)now_tick<=now_tick+1;
    wire [175:0] section;
    wire tx;
    wire [23:0] detail={flags,20'd231457};
    wire [159:0] status={32'd0,16'd3,16'd0,-32'sd104,fid,8'd0,8'hb8,16'h39a5};
    wire [175:0] c1={8'hc1,8'h03,8'd4,detail,8'd2,8'd1,16'd12001,16'd10005,
                     2'b11,10'd248,20'd15680,fid,16'h4da5};
    region_record_v10 #(.EPOCH(EPOCH)) record(
        clk,rst,begin_frame,cancel,commit,fid,valid,!flags,|flags,detail,
        flags ? 20'd0:20'd14522,flags ? 20'd0:20'd95150,
        flags ? 32'd0:32'h39a54da5,flags ? 4'd0:4'hf,section);
    latency_uart_v9 link(clk,rst,rx,tx,sample,status,commit,fid,32'd0,now_tick,
        commit,c1,section);
    integer i,n;
    reg [7:0] ch;
    initial begin
        wait(!rst);
        forever begin
            @(negedge tx);
            repeat(14)@(negedge clk);
            if(tx!==0)$fatal(1,"start");
            for(i=0;i<8;i=i+1)begin
                repeat(29)@(negedge clk);
                ch[i]=tx;
            end
            repeat(29)@(negedge clk);if(tx!==1)$fatal(1,"stop1");
            repeat(29)@(negedge clk);if(tx!==1)$fatal(1,"stop2");
            $display("BYTE %02x",ch);
        end
    end
    task frame;
        input [31:0] id;
        input integer mode;
        begin
            @(negedge clk);
            fid=id;begin_frame=1;flags=(mode==3) ? 8:0;
            @(negedge clk);begin_frame=0;
            @(negedge clk);valid=mode!=1;
            @(negedge clk);valid=mode==2;
            @(negedge clk);valid=0;
            @(negedge clk);commit=(mode!=4);cancel=(mode==4);sample=(mode==0);
            @(negedge clk);commit=0;sample=0;cancel=0;
        end
    endtask
    initial begin
        repeat(10)@(negedge clk);
        rst=0;
        // clean + concurrent A539, missing, double, invalid, dropped.
        for(n=0;n<5;n=n+1)begin
            frame(32'h100+n,n);
            repeat(25000)@(negedge clk);
        end
        // an overwritten slot must have a sticky error in the next packets
        frame(32'h105,0);frame(32'h106,0);
        // Two status frames plus C1 and D1 require more than 28,000 clocks.
        repeat(32000)@(negedge clk);
        frame(32'h107,0);
        repeat(25000)@(negedge clk);
        $display("DRAINED");
        $finish;
    end
endmodule
