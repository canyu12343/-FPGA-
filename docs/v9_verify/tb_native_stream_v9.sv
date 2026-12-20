// Board datapath and timestamping are instantiated unchanged. The chip
// primitive wrappers, sensor lock and MDIO link are driven by the fixture.
// Icarus tb_io_chain_v9 additionally checks both edges of actual RGMII.
module io_clocks_v8(input clk,output pix,tx,locked);
  assign pix=tb_native_stream_v9.pix;
  assign tx=tb_native_stream_v9.tx;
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
module tb_native_stream_v9(
 input clk,rstn,tx,pix,key,lock_ok,link_ok,
 input pc1,pc2,vs1,vs2,h1,h2,input [7:0] left,right,
 output reg [10:0] x,output reg [9:0] y,output reg valid,pattern,
 output reg [31:0] display_id,output [23:0] rgb,output de,hs,vs,
 output [7:0] octet,output en,err,output [31:0] lost,id,
 output [12:0] queued1,queued2,output reg hazard,
 output [13:0] wait_cyc,output [7:0] led,output [15:0] dline,
 output busy,output scanning,output scan_bank,output write1,output write2,
 output wb1,wb2,output [18:0] addr1,addr2,output [8:0] released
);
    tri1 [2:1] scl,sda;
    tri1 hds,hdd,mdio;
    io_v9 dut(.clk(clk),.rstn(rstn),.key(key),.uart_rx(1'b1),.led(led),
       .cam1_pclk(pc1),.cam1_href(h1),.cam1_vsync(vs1),.cam1_data(left),
       .cam2_pclk(pc2),.cam2_href(h2),.cam2_vsync(vs2),.cam2_data(right),
       .hd_scl(hds),.hd_sda(hdd),.mdio(mdio),.i2c_scl(scl),.i2c_sda(sda),
       .de_out(de),.hs_out(hs),.vs_out(vs),
       .r_out(rgb[23:16]),.g_out(rgb[15:8]),.b_out(rgb[7:0]));
    always_comb begin
       force dut.stream_ok=lock_ok;
       force dut.link=link_ok;
    end
    assign octet=dut.octet;
    assign en=dut.tx_en;
    assign err=dut.underflow || (|dut.overflow);
    assign busy=dut.busy;assign lost=dut.lost;assign id=dut.fid;
    assign queued1=dut.left.wp-dut.left.rp;
    assign queued2=dut.right.wp-dut.right.rp;
    assign wait_cyc=dut.preview.fetch?dut.preview.idle:0;
    assign dline=dut.pair_dline;
    assign scanning=dut.preview.scanning;
    assign scan_bank=dut.preview.scan_bank;
    assign write1=dut.left.wr;assign write2=dut.right.wr;
    assign wb1=dut.left.wb;assign wb2=dut.right.wb;
    assign addr1=dut.left.wa;assign addr2=dut.right.wa;
    assign released=dut.preview.fetched;
    always @(posedge tx) begin
       if(!rstn) hazard<=0;
       else if(dut.busy && !dut.test && dut.mac.pos>=63 && dut.mac.pos<=1342 &&
               (dut.store_bank!=dut.read_bank || dut.rd!=dut.mac_rd)) hazard<=1;
    end
    reg [10:0] px;
    reg [9:0] py;
    reg pv,pb;
    reg [31:0] frame;
    always @(posedge pix) begin
        px<=dut.preview.x;py<=dut.preview.y;pv<=dut.preview.live;
        pb<=dut.preview.display_bars;frame<=dut.display_id;
        x<=px;y<=py;valid<=pv;pattern<=pb;display_id<=frame;
    end
endmodule
