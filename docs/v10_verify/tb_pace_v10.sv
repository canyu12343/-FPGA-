// Only simulated data enters either queue. Compare MAC bytes asynchronously.
module tb_pace_v10(
    input clk,tx,rst,link,launch,commit,cancel,valid,sof,eol,
    input [31:0] fid,input [55:0] sample,
    output [31:0] commits,rejects,overruns,output unequal,
    output [7:0] prior,updated,output before_en,after_en,output [5:0] slots,output drain,
    output fault
);
    wire [511:0] cert={16{fid^32'hac73225b}};
    wire busy0,full0,bad0,busy,full,bad;
    wire [31:0] a,b,c;
    queue_reference #(.AW(5),.EPOCH(89)) refq(
        clk,rst,launch,commit,cancel,fid,fid[15:0],valid,sof,eol,sample,cert,
        busy0,full0,bad0,a,b,c,tx,rst,link,before_en,prior);
    contest_queue_v10 #(.AW(5),.EPOCH(89)) dut(
        clk,rst,launch,commit,cancel,fid,fid[15:0],valid,sof,eol,sample,cert,
        busy,full,bad,commits,rejects,overruns,tx,rst,link,after_en,updated);
    assign slots=dut.wp-dut.rp;
    assign drain=dut.pacing_drain;
    assign unequal={busy0,full0,bad0,a,b,c}!={busy,full,bad,commits,rejects,overruns};
    assign fault=dut.start && (dut.empty || dut.busy || dut.done);
endmodule
