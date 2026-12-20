// Only the external lock/readback and device primitives are modelled here.
module io_clocks_v8(input clk,output pix,tx,locked);
  assign pix=tb_depth_stream_v9.pix;
  assign tx=tb_depth_stream_v9.tx;
  assign locked=1;
endmodule
module reset_v8(input clk,arst,output rst);
  reg [3:0] sync;
  always @(posedge clk or posedge arst) if(arst)sync<=15;else sync<={sync[2:0],1'b0};
  assign rst=sync[3];
endmodule
module GTP_ODDR_E1(input CLK,CE,RS,D0,D1,output Q);
  assign Q=CLK?D0:D1;
endmodule
module tb_depth_stream_v9(
 input clk,rstn,tx,pix,key,lock_ok,link_ok,
 input pc1,pc2,vs1,vs2,h1,h2,input [7:0] left,right,

 output reg [10:0] vx,output reg [9:0] vy,output reg image,output [23:0] rgb,output de,hs,vs,
 output [7:0] octet,output en,booted,failed,launch,cancel,commit,valid,
 output [31:0] lost,ok,id,ofid,done,drops,admissions,overruns,commits,rejects,sent,skip,
 output [3:0] rj,reason,output [1:0] overflow,owner,viewer,
 output [7:0] fault,chunks,lc,rc,conf,output [15:0] q,dline,
 output first,last,fire,output [7:0] il,ir,output [4:0] lq,rq,oq,
 output [31:0] yx,output ack,pub,active,request,output line_ok
);
    wire [7:0] led;
    tri1 [2:1] scl,sda;
    tri1 hds,hdd,mdio;
    depth_board_v9 dut(.clk(clk),.rstn(rstn),.key(key),.uart_rx(1'b1),.led(led),
       .cam1_pclk(pc1),.cam1_href(h1),.cam1_vsync(vs1),.cam1_data(left),
       .cam2_pclk(pc2),.cam2_href(h2),.cam2_vsync(vs2),.cam2_data(right),
       .hd_scl(hds),.hd_sda(hdd),.mdio(mdio),.i2c_scl(scl),.i2c_sda(sda),
       .de_out(de),.hs_out(hs),.vs_out(vs),
       .r_out(rgb[23:16]),.g_out(rgb[15:8]),.b_out(rgb[7:0]));
    always_comb begin

       force dut.init_done=lock_ok;
       force dut.ae_locked=lock_ok;
       force dut.cam1_ok=lock_ok;
       force dut.cam2_ok=lock_ok;
       force dut.flip_hw_ok=lock_ok;
       force dut.init_err_flags=0;
       force dut.vts_locked=lock_ok;
       force dut.vts_fault=0;
       force dut.link=link_ok;
    end
    assign octet=dut.octet;
    assign en=dut.tx_en;
    assign booted=dut.booted;
    assign failed=dut.boot_failure;
    assign dline=dut.pair_dline;
    assign overflow=dut.overflow;
    assign fault=dut.faults;
    assign rj=dut.join_errors;
    assign sent=dut.published;
    assign skip=dut.skipped;
    assign lost=dut.lost;
    assign ok=dut.ok;
    assign line_ok=dut.line_ok;
    assign request=dut.pair_valid;
    assign id=dut.pair_id;
    assign lq=dut.engine.cam_a.wp-dut.engine.cam_a.rp;
    assign rq=dut.engine.cam_b.wp-dut.engine.cam_b.rp;
    assign oq=dut.engine.outq.wp-dut.engine.outq.rp;
    assign admissions=dut.engine.admitted;
    assign valid=dut.engine.v;
    assign chunks=dut.engine.received;
    assign fire=dut.engine.fire;
    assign il=dut.engine.raw_l;
    assign ir=dut.engine.raw_r;
    assign launch=dut.engine.launch;
    assign cancel=dut.engine.cancel;
    assign commit=dut.engine.commit;
    assign active=dut.engine.active;
    assign ofid=dut.engine.ofid;
    assign yx={6'd0,dut.engine.rows.y,6'd0,dut.engine.rows.x};
    assign first=dut.engine.first;
    assign last=dut.engine.last;
    assign done=dut.engine.done;
    assign drops=dut.engine.drops;
    assign reason=dut.engine.reason;
    assign overruns=dut.engine.overruns;
    assign commits=dut.engine.commits;
    assign rejects=dut.engine.rejects;
    assign lc=dut.engine.l;
    assign rc=dut.engine.r;
    assign q=dut.engine.q;
    assign conf=dut.engine.confidence;
    assign owner=dut.engine.preview.writer;
    assign viewer=dut.engine.preview.reader;
    assign ack=dut.engine.preview.ack;
    assign pub=dut.engine.preview.pub;
    reg [10:0] vx0;
    reg [9:0] vy0;
    always @(posedge pix)begin
        vx0<=dut.engine.preview.x;vy0<=dut.engine.preview.y;
        vx<=vx0;vy<=vy0;image<=!dut.engine.preview.pattern;
    end
endmodule
