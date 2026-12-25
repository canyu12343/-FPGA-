// Compare every visible clock at the existing board pins and both mailbox owners.
module tb_board_io_v10(
    input clk,rst,tx,pix,link,bars,launch,commit,cancel,valid,sof,eol,
    input [31:0] fid,input [55:0] sample,
    output wire [3:0] different,output wire enabled,output wire [7:0] data,
    output wire [31:0] commits,rejects,overruns,published,skipped,
    output wire [23:0] rgb,output wire de,hs,vs,live,output wire [1:0] reader,writer,
    output wire [10:0] vx, output wire [9:0] vy, output wire over_address
);
    wire [511:0] cert={16{fid^32'hb1397f12}};
    wire busy,tail,bad,busy0,tail0,bad0,en0;
    wire [7:0] old;
    wire [31:0] c0,r0,o0,p0,s0;
    wire [23:0] rgb0;
    wire de0,hs0,vs0,live0;
    contest_queue_v9 #(.CAL_ID(32'h71624310),.CALIBRATED(1)) q0(
      clk,rst,launch,commit,cancel,fid,fid[15:0],valid,sof,eol,sample,cert,
      busy0,tail0,bad0,c0,r0,o0,tx,rst,link,en0,old);
    contest_queue_v10 #(.CAL_ID(32'h71624310),.CALIBRATED(1)) q(
      clk,rst,launch,commit,cancel,fid,fid[15:0],valid,sof,eol,sample,cert,
      busy,tail,bad,commits,rejects,overruns,tx,rst,link,enabled,data);
    contest_view_v9 a(clk,rst,launch,commit,cancel,valid,sample[7:0],sample[23:8],
      p0,s0,pix,rst,bars,rgb0,de0,hs0,vs0,live0);
    contest_view_v10 b(clk,rst,launch,commit,cancel,valid,sample[7:0],sample[23:8],
      published,skipped,pix,rst,bars,rgb,de,hs,vs,live);
    assign different[0]={busy0,tail0,bad0,c0,r0,o0,p0,s0}!={busy,tail,bad,commits,rejects,overruns,published,skipped};
    assign different[1]={en0,old,q0.start,q0.rp,q0.wp,q0.busy,q0.done}!={enabled,data,q.start,q.rp,q.wp,q.busy,q.done};
    assign different[2]={rgb0,de0,hs0,vs0,live0}!={rgb,de,hs,vs,live};
    assign different[3]={a.writer,a.reader,a.ack,a.pub}!={b.writer,b.reader,b.ack,b.pub};
    assign writer=b.writer;
    assign reader=b.reader;
    assign vx=b.x;
    assign vy=b.y;
    assign over_address=b.ra>=76800 || b.tap && b.ptr>=76800 || q.start && (q.empty || q.done || q.busy);
endmodule
