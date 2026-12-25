`timescale 1ns/1ps
module tb_depth_queue_v9;
    reg clk=0,tx=0,rst=1,trst=1;
    always #18.518 clk=~clk;
    always #4 tx=~tx;
    reg start=0,accept=0,abort_f=0,v=0,sof=0,eol=0,link=1;
    reg [31:0] fid=0;
    reg [39:0] pixel=0;
    wire active,complete,failed,en;
    wire [7:0] oct;
    wire [31:0] commits,rejects,overruns;
    depth_queue_v9 #(.W(64),.H(16),.AW(2),.CAL_ID(32'h4310fe55),.EPOCH(16'h107),.CALIBRATED(1),.SWAP(1))
        dut(clk,rst,start,accept,abort_f,fid,-16'sd2,v,sof,eol,pixel,active,complete,failed,
            commits,rejects,overruns,tx,trst,link,en,oct);
    integer sink,octets=0,gap=999,packets=0;
    initial sink=$fopen("blocks.bin","wb");
    always @(negedge tx) begin
        if(en) begin
            if(!octets && gap<12)$fatal(1,"short IFG");
            $fwrite(sink,"%c",oct);
            octets=octets+1;
            gap=0;
        end else begin
            gap=gap+1;
            if(octets) begin
                if(octets!=1366)$fatal(1,"wrong byte count %0d",octets);
                packets=packets+1;
                octets=0;
            end
        end
    end
    task automatic drive(input integer seq,input integer mode);
        integer i;
        begin
            @(negedge clk);fid=seq;start=1;
            @(negedge clk);start=0;
            for(i=0;i<1024;i=i+1) begin
                v=1;sof=(i==0);eol=(i%64==63);
                if(mode==2 && i==66)eol=1;
                pixel[7:0]=i+seq;pixel[15:8]=i*13+seq;
                pixel[31:16]=(i%17==0)?65535:i*5;
                pixel[39:32]=i^seq;
                @(negedge clk);v=0;sof=0;eol=0;
                if(i%4==1)repeat(2)@(negedge clk);
            end
            if(mode!=2 && (!complete || failed))$fatal(1,"did not complete");
            if(mode==2 && !failed)$fatal(1,"missing bad marker");
            repeat(650)@(negedge clk);
            if(mode==1)abort_f=1;else accept=1;
            @(negedge clk);accept=0;abort_f=0;
            repeat(450)@(negedge clk);
        end
    endtask
    initial begin
        repeat(6)@(negedge clk);rst=0;trst=0;
        drive(32'hfffffffe,0);
        drive(32'hffffffff,1);
        drive(0,2);
        drive(1,0);
        link=0;
        drive(2,0);
        link=1;
        drive(3,0);
        if(packets!=15 || commits!=4 || rejects!=2 || overruns!=0)
            $fatal(1,"summary packets %0d commits %0d rejects %0d ov %0d",packets,commits,rejects,overruns);
        $fclose(sink);
        $display("PASS 15 blocks, 4 commits, 2 aborted frames, one offline frame, counter wrap");
        $finish;
    end
    initial #1300000 $fatal(1,"timeout");
endmodule
