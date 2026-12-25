// Dual-clock loop from raw samples to wire including the actual LED logic.
`timescale 1ns/1ps
module tb_contest_packet_v9;
    localparam W=64,H=24,N=W*H,D=96;
    reg clk=0,tx=0,rst=1,trst=1,start=0,abort_frame=0,commit=0,link=1,allow=1;
    always #18.518 clk=~clk;
    always #4 tx=~tx;
    reg [31:0] fid=0;
    reg [63:0] now=64'hfffffffe_ffffe800,stamp=0;
    always @(posedge clk)now<=now+1;
    reg fire=0,first_in=0,end_in=0,v=0,first=0,eol=0,loc_v=0;
    reg [15:0] raw,q,rect;
    reg [7:0] conf;
    wire [15:0] matched;
    wire re,empty,drained,cert_ready,active,complete,failed,en;
    wire [9:0] peak;
    wire [511:0] cert;
    wire [2:0] lamps;
    wire [7:0] oct;
    wire [31:0] commits,rejects,overruns;
    contest_join_v9 #(.W(W),.H(H),.AW(9)) raw_join(
        clk,rst,start,abort_frame,commit,fire,first_in,end_in,raw,v,first,eol,
        matched,re,empty,drained,peak);
    contest_stats_v9 #(.W(W),.H(H),.CALIBRATED(1),.FB_Q6(640000),.MIN_VALID(300)) monitor(
        clk,rst,start,abort_frame,commit,allow,stamp,now,-32'sd500,32'd1828,32'd1829,
        v,first,eol,q,conf,loc_v,1'b1,1'b0,1'b1,12'd22,12'd2,12'd39,12'd20,
        -32'sd10,32'sd19,32'sd420,cert,cert_ready,lamps);
    contest_queue_v9 #(.W(W),.H(H),.AW(2),.CAL_ID(32'h4310fe55),.EPOCH(16'h107),
        .CALIBRATED(1),.SWAP(1)) queue(
        clk,rst,start,commit,abort_frame,fid,16'sd0,v,first,eol,{conf,q,rect,matched},cert,
        active,complete,failed,commits,rejects,overruns,tx,trst,link,en,oct);

    integer sink,octets=0,gap=999,packets=0;
    initial sink=$fopen("osc9.bin","wb");
    always @(negedge tx) begin
        if(en) begin
            if(!octets && gap<12)$fatal(1,"short IFG");
            if(^oct===1'bx)$fatal(1,"unknown wire data");
            $fwrite(sink,"%c",oct);octets=octets+1;gap=0;
        end else begin
            gap=gap+1;
            if(octets) begin
                if(octets!=1494)$fatal(1,"wrong byte count %0d",octets);
                packets=packets+1;octets=0;
            end
        end
    end
    task automatic drive(input integer seq,input integer mode);
        integer i,j,u;
        begin
            @(negedge clk);fid=seq;start=1;stamp=now-36;
            @(negedge clk);start=0;
            for(i=0;i<N+D;i=i+1)begin
                j=i-D;u=j%W;
                fire=i<N;first_in=i==0;end_in=i%W==W-1;
                raw[7:0]=i+seq;raw[15:8]=i*13+seq;
                if(mode==3 && i==20)end_in=1;
                v=j>=0;first=j==0;eol=u==W-1;
                if(mode==2 && j==66)eol=1;
                rect[7:0]=j*11-seq;rect[15:8]=j*5+seq;
                q=(j%17==0 || mode==4) ? 65535 :
                  ((mode==5) ? 128 : (u<12) ? 896 : (u>=26 && u<38) ? 1536 : 320);
                conf=j%23==0 ? 8'h12:8'h02;
                if(j>=0 && (matched[7:0]!==((j+seq)&255) || matched[15:8]!==((j*13+seq)&255)))
                    $fatal(1,"raw/rect drift at %0d %04x",j,matched);
                @(negedge clk);
                fire=0;v=0;first_in=0;first=0;end_in=0;eol=0;
                @(negedge clk);
            end
            repeat(8)@(negedge clk);loc_v=1;
            @(negedge clk);loc_v=0;
            repeat(320)@(negedge clk);
            if(mode==2 && (!failed || !re))$fatal(1,"bad output line");
            if(mode==3 && (!re || drained))$fatal(1,"bad input line");
            if(mode!=2 && mode!=3 && !(complete && !failed && cert_ready && drained && !re))
                $fatal(1,"frame not ready cert=%d flag=%d raw=%d",cert_ready,failed,re);
            if(mode>=1 && mode<=3)abort_frame=1;else commit=1;
            @(negedge clk);abort_frame=0;commit=0;
            repeat(550)@(negedge clk);
            if((mode==0 && lamps!==4) || (mode==4 && lamps!==6) || (mode==5 && lamps!==1))
                $fatal(1,"incorrect LED %d mode %0d",lamps,mode);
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
        drive(3,4);
        drive(4,5);
        drive(5,3);
        drive(6,0);
        allow=0;#1;if(lamps!==6)$fatal(1,"lost sync not visible");
        if(packets!=54 || commits!=6 || rejects!=3 || overruns!=0 || peak!=D)
            $fatal(1,"summary packets %0d commits %0d rejects %0d ov %0d peak %0d",packets,commits,rejects,overruns,peak);
        $fclose(sink);
        $display("PASS OSC9 54 packets, 6 commits, raw and Q6 row faults, abort, wrap, offline, LEDs");
        $finish;
    end
    initial #2400000 $fatal(1,"timeout");
endmodule
