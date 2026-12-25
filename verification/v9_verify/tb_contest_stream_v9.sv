// Only the external lock/readback and device primitives are modelled here.
module io_clocks_v8(input clk,output pix,tx,locked);
  assign pix=tb_contest_stream_v9.pix;
  assign tx=tb_contest_stream_v9.tx;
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
module tb_contest_stream_v9(
 input clk,rstn,tx,pix,key,lock_ok,link_ok,
 input pc1,pc2,vs1,vs2,h1,h2,input [7:0] left,right,

 output reg [10:0] vx,output reg [9:0] vy,output reg image,output [23:0] rgb,output de,hs,vs,
 output [7:0] octet,output en,booted,failed,launch,cancel,commit,valid,
 output [31:0] lost,ok,id,ofid,done,drops,admissions,overruns,commits,rejects,sent,skip,
 output [3:0] rj,reason,output [1:0] overflow,owner,viewer,
 output [7:0] fault,chunks,lc,rc,conf,output [15:0] q,dline,
 output first,last,fire,output [7:0] il,ir,output [4:0] lq,rq,output [5:0] oq,
 output [16:0] raw_peak,output [15:0] joined_pair,output signed [31:0] dt,output [31:0] href_l,href_r,output [31:0] yx,output ack,pub,active,request,output line_ok
);
    wire [7:0] led;
    tri1 [2:1] scl,sda;
    tri1 hds,hdd,mdio;
    contest_board_v9 dut(.clk(clk),.rstn(rstn),.key(key),.uart_rx(1'b1),.led(led),
       .cam1_pclk(pc1),.cam1_href(h1),.cam1_vsync(vs1),.cam1_data(left),
       .cam2_pclk(pc2),.cam2_href(h2),.cam2_vsync(vs2),.cam2_data(right),
       .hd_scl(hds),.hd_sda(hdd),.mdio(mdio),.i2c_scl(scl),.i2c_sda(sda),
       .de_out(de),.hs_out(hs),.vs_out(vs),
       .r_out(rgb[23:16]),.g_out(rgb[15:8]),.b_out(rgb[7:0]));
    assign raw_peak=dut.engine.raw_peak;
    assign joined_pair=dut.engine.raw_pair;
    assign dt=dut.pair_dt_cyc;
    assign href_l=dut.line_left;
    assign href_r=dut.line_right;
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
    assign request=dut.pair_ready;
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

// Only for a streaming bench. These three drivers represent already
// initialized peripherals, originally injected through hierarchical force.
// NO board or FPGA design may compile this file. Verify the actual SCCB,
// servo and MDIO engines separately (including real board tests).
module ov5640_dual_init_sync #(
    parameter integer FRAME_SYNC=1,CLK_FREQ=27000000,POR_CYCLES=675000,
    RST_CYCLES=270000,AE_CYCLES=2700000,I2C_TIMEOUT=270000
)(
    input clk,rst,inout [2:0] i2c_scl,i2c_sda,
    output cam1_ok,cam2_ok,ae_locked,init_done,
    input vsync1,vsync2,
    output flip_verified,output [1:0] first_bad_bus,output [15:0] first_bad_addr,
    output [7:0] first_expected,first_actual,output [1:0] retry_count,
    input vts_valid,vts_eye,input [15:0] vts_value,
    output vts_ready,vts_done,vts_failed,output [3:0] err_flags
);
   assign {cam1_ok,cam2_ok,ae_locked,init_done,flip_verified}={5{tb_contest_stream_v9.lock_ok}};
   assign {first_bad_bus,first_bad_addr,first_expected,first_actual,retry_count}=36'b0;
   assign {vts_ready,vts_done,vts_failed,err_flags}=7'b0;
   assign i2c_scl=3'bzzz;
   assign i2c_sda=3'bzzz;
endmodule

module vts_servo_fine_v9 #(parameter integer NOMINAL=984,MAX_STEP=8,STALE_CYC=5400000)(
    input clk,rst_n,enable,pair_valid,line_ok,input signed [31:0] dt,input [31:0] line_left,line_right,
    output cmd_valid,cmd_eye,output [15:0] cmd_value,
    input cmd_ready,cmd_done,cmd_failed,output locked,fault,output [15:0] corrections
);
   assign locked=tb_contest_stream_v9.lock_ok;
   assign {cmd_valid,cmd_eye,cmd_value,fault,corrections}=35'b0;
endmodule

module phy_v8(input clk,rst,output mdc,inout mdio,output link,found);
   assign link=tb_contest_stream_v9.link_ok;
   assign found=1;
   assign mdc=0;
   assign mdio=1'bz;
endmodule

