// Decode the actual wire, not the transmitter's internal byte-enable signal.
module tb_diag_uart_v9 #(parameter DIV=3,N=305);
    localparam T=58*(11*DIV+1);
    reg clk=0,rst=1,pe=0,re=0;
    always #1 clk=~clk;
    reg [31:0] id=32'hfffffffa;
    reg [15:0] done=0;
    wire [383:0] payload={
        16'h1256,16'hee1a,16'h9415,16'd19200,done,done,32'd1,32'hfffffffc,
        8'd0,8'd0,16'd0,16'd28,16'd1829,16'd1828,
        32'd3,id[15:0],id[15:0],16'd0,-32'sd105,id};
    wire tx,overflow;
    diag_uart_v9 #(.UART_DIV(DIV),.QUIET_CYC(8*T)) dut(
        .clk(clk),.rst(rst),.pair_event(pe),.replay_event(re),.payload(payload),
        .diag(6'h20),.flags(8'h3b),.status(7'h2c),.uart_tx(tx),.overflow(overflow));

    integer fd,bitno,count=0;
    reg [7:0] octet;
    initial begin
        fd=$fopen("packets.bin","wb");
        if(fd==0)$fatal(1,"open packets");
        forever begin
            @(negedge tx);
            repeat(DIV/2)@(negedge clk);
            if(tx!==0)$fatal(1,"bad start");
            for(bitno=0;bitno<8;bitno=bitno+1)begin
                repeat(DIV)@(negedge clk);octet[bitno]=tx;
            end
            repeat(DIV)@(negedge clk);if(tx!==1)$fatal(1,"stop1");
            repeat(DIV)@(negedge clk);if(tx!==1)$fatal(1,"stop2");
            if(^octet===1'bx)$fatal(1,"unknown");
            $fwrite(fd,"%c",octet);count=count+1;
        end
    end
    task offer(input integer pair_in,input integer replay_in);
        begin
            @(negedge clk);
            if(pair_in)id=id+1;
            if(replay_in)done=done+1;
            pe=pair_in;re=replay_in;
            @(negedge clk);pe=0;re=0;
        end
    endtask
    task drain;
        begin
            repeat(2)@(negedge clk);
            while(dut.active || dut.level!=0 || dut.busy)@(negedge clk);
        end
    endtask
    integer i,packets;
    initial begin
        repeat(7)@(negedge clk);rst=0;
        // Reproduce a heartbeat already on the line, then two pair arrivals.
        @(negedge tx);offer(1,0);offer(1,0);
        // Push the third pair on the same edge as a full-queue pop.
        wait(dut.pop===1);offer(1,0);drain();
        if(overflow || count!=4*58)$fatal(1,"collision lost packets %0d",count);
        for(i=4;i<=N;i=i+1)begin
            if(i<=18 && i%2==0)offer(1,1);
            else begin
                offer(1,0);
                if(i<=18)offer(0,1);
            end
            drain();
        end
        packets=1+N+7;
        if(done!=15 || overflow || count!=packets*58)$fatal(1,"normal run %0d",count);
        $display("PASS UART DIV=%0d 8N2 packets=%0d pairs=%0d completions=%0d",DIV,packets,N,done);
        // Saturate shifter + two waiting slots. One record must be lost and
        // clearly marked, followed by an overrun-tagged heartbeat.
        offer(1,0);offer(1,0);offer(1,0);offer(1,0);drain();
        if(!overflow || count!=(packets+3)*58)$fatal(1,"overrun");
        @(negedge tx);drain();
        if(!overflow || count!=(packets+4)*58)$fatal(1,"sticky overrun");
        $fclose(fd);
        $display("PASS simultaneous pop/push, tagged heartbeat, sticky overflow");
        $finish;
    end
    initial begin repeat((N+60)*T)@(posedge clk);$fatal(1,"timeout");end
endmodule
