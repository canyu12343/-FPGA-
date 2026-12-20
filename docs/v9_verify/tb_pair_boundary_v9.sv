// Short deterministic test of the actual line reader and a delayed completion credit.
// No sensor data, calibration claims or board timing claims in this unit bench.
`timescale 1ns/1ps
module tb_pair_boundary_v9;
    localparam W=5,H=3;
    reg clk=0,rst=1;
    always #5 clk=~clk;
    reg allow=1,pulse=0,available=1,ready=1,done=0,failure=0;
    reg show=0,ending=0,bad=0;
    reg [9:0] y=0;
    reg [31:0] tag=0,id=0;
    wire [31:0] lseq=id+32'hffffffff,rseq=id+7;
    wire [63:0] stamp={id,id+32'd77};
    wire signed [15:0] phase=id[0] ? -16'sd1:16'sd1;
    wire signed [31:0] dt=id[0] ? -32'sd1711:32'sd1693;
    wire [31:0] line_l=32'd1826+id[1:0],line_r=32'd1825+id[1:0];
    wire active,offer,permit,lp,rp,launch,fire,sof,eol,commit,cancel;
    wire [31:0] a,b,f,cur,accepted,dropped,l,r;
    wire [63:0] ts;
    wire signed [31:0] delta;
    wire signed [15:0] skew;
    wire [7:0] fault;
    wire [9:0] rd;
    wire held;
    wire [31:0] wanted_l=tag+32'hffffffff,wanted_r=tag+7;
`ifdef ELASTIC
    pair_boundary_v9 #(.LIMIT(48)) guard(
        clk,rst,allow,pulse,active,available,lseq,rseq,id,stamp,phase,dt,line_l,line_r,
        permit,offer,a,b,f,ts,skew,delta,l,r,held);
`else
    assign {permit,offer,a,b,f,ts,skew,delta,l,r,held}=
           {allow,pulse,lseq,rseq,id,stamp,phase,dt,line_l,line_r,1'b0};
`endif
    line_pair_v9 #(.W(W),.H(H),.TIMEOUT(2000)) rows(
        clk,rst,permit,offer,a,b,f,skew,show,show,wanted_l,wanted_r,y,y,
        ending,ending,bad,bad,lp,rp,rd,available,ready,done,failure,launch,fire,
        sof,eol,commit,cancel,cur,accepted,dropped,active,fault);
    integer launches=0,pixels=0,cancels=0;
    reg [31:0] last=0;
    always @(posedge clk) begin
        if(!rst && launch) begin
            if(active || !permit || !available || last==f)$fatal(1,"invalid launch %0d",f);
            if(a!=f-1 || b!=f+7 || ts!={f,f+32'd77} || $signed(delta)!=(f[0]?-1711:1693) ||
                $signed(skew)!=(f[0]?-1:1) || l!=1826+f[1:0] || r!=1825+f[1:0])
                $fatal(1,"descriptor torn f=%0d",f);
            launches=launches+1;last=f;pixels=0;
        end
        if(fire) begin
            if(tag!=cur || last!=cur || y!=pixels/W || eol!=(pixels%W==W-1) ||
                sof!=(pixels==0) || lp!=eol || rp!=lp)$fatal(1,"pixel contract");
            pixels=pixels+1;
        end
        if(commit && (cancel || pixels!=W*H))$fatal(1,"invalid commit");
        if(cancel)cancels=cancels+1;
    end
    task step;begin @(negedge clk);end endtask
    task request(input [31:0] k);begin
        id=k;pulse=1;step();pulse=0;#1;
    end endtask
    task send_rows(input [31:0] k);integer i;begin
        if(!active || cur!=k)$fatal(1,"expected launch %0d",k);
        tag=k;show=1;
        for(i=0;i<W*H;i=i+1) begin
            y=i/W;
            if(i==4)begin ready=0;repeat(2)step();ready=1;end
            step();
        end
        y=H;ending=1;step();show=0;ending=0;y=0;
        if(!active || !rows.retired)$fatal(1,"terminal missing");
    end endtask
    task finish_one;begin
        done=1;step();done=0;
        if(!commit)$fatal(1,"commit credit");
        step();
    end endtask
    integer i;
    initial begin
        repeat(3)step();rst=0;
        request(1);send_rows(1);
        // The camera terminal is retired, but the location result has not returned.
        request(2);
`ifndef ELASTIC
        if(accepted!==0 || dropped!==2 || fault!==8'h10 || cancels!=1)$fatal(1,"baseline mismatch");
        $display("REPRO original reader: delayed completion, accepted=%0d dropped=%0d fault=%02x",accepted,dropped,fault);
        $display("PASS reproduced the specific pre-fix failure, not a functional pass");
        $finish;
`else
        if(!held || !active || cancel || dropped!=0)$fatal(1,"lost queued frame");
        id=300;repeat(7)step();finish_one();
        available=0;repeat(3)step();available=1;step();
        if(held || !active || cur!=2)$fatal(1,"wrong recovery");
        send_rows(2);finish_one();
        if(accepted!=2 || dropped!=0 || cancels!=0 || fault!=0)$fatal(1,"paired recovery failed");
        // Core ready and next request at the exact same commit edge.
        request(3);send_rows(3);done=1;step();done=0;
        request(4);step();send_rows(4);finish_one();
        if(accepted!=4 || dropped!=0 || fault!=0)$fatal(1,"collision at commit");
        // One pending while the core is idle. Unlock invalidates it.
        available=0;request(5);allow=0;step();allow=1;available=1;step();
        if(held || active || dropped!=1 || launches!=4)$fatal(1,"lost lock leaked");
        // A stalled core never launches an expired request even if it comes back.
        available=0;request(6);repeat(52)step();available=1;step();
        if(held || active || dropped!=2 || launches!=4)$fatal(1,"timeout leaked");
        // A second arrival during a permanent stall must not overwrite the first silently.
        available=0;request(7);request(8);available=1;step();
        if(!active || cur!=8 || dropped!=3)$fatal(1,"overflow accounting");
        send_rows(8);finish_one();
        request(9);send_rows(9);request(10);allow=0;step();allow=1;step();
        if(active || held || dropped!=5 || cancels!=1)$fatal(1,"active lock loss");
        request(11);send_rows(11);request(12);repeat(52)step();
        if(active || held || dropped!=7 || cancels!=2)$fatal(1,"active timeout");
        request(13);send_rows(13);request(14);request(15);step();
        if(!active || cur!=15 || held || dropped!=9 || cancels!=3)$fatal(1,"active overflow");
        send_rows(15);finish_one();
        // Rejection of a bad row still occurs immediately; the next good pair can proceed.
        request(16);show=1;bad=1;tag=16;step();show=0;bad=0;
        request(17);send_rows(17);finish_one();
        if(accepted!=7 || dropped!=10 || cancels!=4 || held || active)$fatal(1,"accounting");
        // Repeated different completion offsets while preserving every credit.
        request(18);
        for(i=18;i<80;i=i+1)begin
            send_rows(i);request(i+1);repeat(i%41)step();finish_one();step();
        end
        send_rows(80);finish_one();
        if(accepted!=70 || dropped!=10 || cancels!=4 || launches!=74 || held || active)
            $fatal(1,"final accounting %0d/%0d/%0d",accepted,dropped,launches);
        $display("PASS 80 descriptors: %0d commits, %0d explicit faults, %0d cancellations, no torn tuple",accepted,dropped,cancels);
        $finish;
`endif
    end
    initial #1000000 $fatal(1,"timeout");
endmodule
