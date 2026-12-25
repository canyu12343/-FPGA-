module io_v9 #(
    parameter integer CLK_FREQ    = 27000000,
    parameter integer POR_CYCLES  = 675000,
    parameter integer RST_CYCLES  = 270000,
    parameter integer AE_CYCLES   = 2700000
)(
    input  wire       clk,         // D18 = 27 MHz crystal!
    input  wire       rstn,        // C22
    input  wire       key,         // C23 (hold low for test pattern, release for real pairs)
    output wire       uart_tx,     // C24
    input  wire       uart_rx,     // B24
    output wire [7:0] led,
    inout  wire [2:1] i2c_scl,
    inout  wire [2:1] i2c_sda,
    input  wire       cam1_pclk,
    input  wire       cam1_href,
    input  wire       cam1_vsync,
    input  wire [7:0] cam1_data,
    output wire       cam1_reset,
    input  wire       cam2_pclk,
    input  wire       cam2_href,
    input  wire       cam2_vsync,
    input  wire [7:0] cam2_data,
    output wire       cam2_reset,
    output wire       rstn_out, pix_clk,hs_out,vs_out,de_out,
    output wire [7:0] r_out,g_out,b_out,
    inout wire hd_scl,hd_sda,mdio,output wire mdc,txc,txctl,output wire [3:0] txd
);
    wire pix,tx,locked;
    io_clocks_v8 clocks(clk,pix,tx,locked);
    wire prst,trst;
    reset_v8 rp(pix,!locked || !rstn,prst);
    reset_v8 rt(tx,!locked || !rstn,trst);
    wire reset_ext=rstn && locked;
    reg [2:0] rst_sync;
    always @(posedge clk or negedge reset_ext) begin
        if (!reset_ext) rst_sync <= 3'b111;
        else       rst_sync <= {rst_sync[1:0], 1'b0};
    end
    wire rst   = rst_sync[2];
    wire rst_n = ~rst;

    reg [19:0] cam_por;
    always @(posedge clk) begin
        if (rst) cam_por <= 20'd0;
        else if (!cam_por[19]) cam_por <= cam_por + 20'd1;
    end
    assign cam1_reset = cam_por[19];
    assign cam2_reset = cam_por[19];

    // 1. Fault-checked dual OV5640 SCCB initializer (HW 180-deg flip + Master-Slave AE lock)
    wire cam1_ok, cam2_ok, ae_locked, init_done;
    wire [3:0] init_err_flags;
    wire flip_hw_ok, vts_req,vts_eye,vts_ready,vts_done,vts_failed,vts_locked,vts_fault;
    wire [15:0] vts_value,vts_app,first_addr;
    wire [1:0] first_bus, retry_count;
    wire [7:0] first_expected, first_actual;
    wire [31:0] line_left, line_right;
    wire line_valid;
    wire unused_scl,unused_sda;
    ov5640_dual_init_sync #(.FRAME_SYNC(1),
        .CLK_FREQ(CLK_FREQ), .POR_CYCLES(POR_CYCLES),
        .RST_CYCLES(RST_CYCLES), .AE_CYCLES(AE_CYCLES)
    ) u_init (
        .clk(clk), .rst(rst || !cam_por[19]),
        .i2c_scl({i2c_scl,unused_scl}), .i2c_sda({i2c_sda,unused_sda}),
        .cam1_ok(cam1_ok), .cam2_ok(cam2_ok),
        .vsync1(cam1_vsync),.vsync2(cam2_vsync),.flip_verified(flip_hw_ok),
        .first_bad_addr(first_addr),.first_bad_bus(first_bus),.retry_count(retry_count),
        .first_expected(first_expected),.first_actual(first_actual),
        .vts_valid(vts_req),.vts_eye(vts_eye),.vts_value(vts_value),
        .vts_ready(vts_ready),.vts_done(vts_done),.vts_failed(vts_failed),
        .ae_locked(ae_locked), .init_done(init_done),
        .err_flags(init_err_flags)
    );
    wire [1:0] started,finished,good;
    wire arm,pub,bank;
    reg ack;
    wire [31:0] fid,lost;
    wire [18:0] rd;
    wire [7:0] l,r;
    reg c1_vs_tog,c2_vs_tog,vs_l,vs_r;
    wire cam1_rst,cam2_rst;
    reset_v8 rc1(cam1_pclk,rst,cam1_rst);
    reset_v8 rc2(cam2_pclk,rst,cam2_rst);
    always @(posedge cam1_pclk)
       if(cam1_rst) begin vs_l<=0;c1_vs_tog<=0;end else begin vs_l<=cam1_vsync;if(cam1_vsync && !vs_l)c1_vs_tog<=~c1_vs_tog;end
    always @(posedge cam2_pclk)
       if(cam2_rst) begin vs_r<=0;c2_vs_tog<=0;end else begin vs_r<=cam2_vsync;if(cam2_vsync && !vs_r)c2_vs_tog<=~c2_vs_tog;end
    wire [63:0] mono_time, pair_tL, pair_tR;
    wire        pair_valid;
    wire [31:0] pair_id, c1_fcnt, c2_fcnt, pair_fcnt, stale_drops;
    wire signed [31:0] pair_dt_cyc;
    wire signed [15:0] pair_dline;

    pair_timestamp_v6 #(.MEASURE_HREF(1), .LINE_CYCLES(1800), .MAX_SKEW_CYC(450000)) u_pts (
        .line_left(line_left),.line_right(line_right),.line_valid(line_valid),
        .href_left_async(cam1_href), .href_right_async(cam2_href),
        .clk(clk), .rst_n(rst_n),
        .cam1_vs_tog_async(c1_vs_tog), .cam2_vs_tog_async(c2_vs_tog),
        .mono_time(mono_time), .pair_valid(pair_valid), .pair_id(pair_id),
        .pair_t_left(pair_tL), .pair_t_right(pair_tR),
        .pair_dt_cyc(pair_dt_cyc), .pair_dline(pair_dline),
        .stat_cam1_frames(c1_fcnt), .stat_cam2_frames(c2_fcnt),
        .stat_paired_frames(pair_fcnt), .stat_stale_drops(stale_drops)
    );
    wire line_ok = line_valid && line_left<=line_right+4 && line_right<=line_left+4;
    vts_servo_v7 #(.STALE_CYC(CLK_FREQ/5)) servo(
        .clk(clk),.rst_n(rst_n),.enable(init_done && ae_locked),
        .line_ok(line_ok),.pair_valid(pair_valid),.dline(pair_dline),
        .cmd_valid(vts_req),.cmd_eye(vts_eye),.cmd_value(vts_value),
        .cmd_ready(vts_ready),.cmd_done(vts_done),.cmd_failed(vts_failed),
        .locked(vts_locked),.fault(vts_fault),.corrections(vts_app));


    wire stream_ok=vts_locked && line_ok && flip_hw_ok && ae_locked && !vts_fault &&
                  !init_err_flags && pair_dline>=-2 && pair_dline<=2;
    pair_slots_v8 slots(clk,rst,pair_valid,stream_ok,pair_id,stale_drops,
       started,finished,good,ack,arm,pub,bank,fid,lost);
    reg read_bank;
    wire store_bank;
    wire [18:0] mac_rd;
    wire [1:0] reply,owner,token,overflow;
    wire underflow;
    wire [31:0] display_id;
    vga_store_v9 left(cam1_pclk,rst,cam1_vsync,cam1_href,cam1_data,arm,
       finished[0],good[0],started[0],tx,store_bank,rd,l,token[0],owner[0],reply[0],overflow[0]);
    vga_store_v9 right(cam2_pclk,rst,cam2_vsync,cam2_href,cam2_data,arm,
       finished[1],good[1],started[1],tx,store_bank,rd,r,token[1],owner[1],reply[1],overflow[1]);

    reg [22:0] por;
    always @(posedge clk) if(rst) por<=0;else if(!por[22]) por<=por+1'b1;
    assign rstn_out=por>=23'd1350000;
    wire init_rst=rst || !por[22];
    wire hd_ok,hd_err,found,link;
    ms7210_v8 hd(clk,init_rst,hd_scl,hd_sda,hd_ok,hd_err);
    phy_v8 phy(clk,init_rst,mdc,mdio,link,found);
    wire busy,done,tap,en,live;
    wire [15:0] pair;
    wire [7:0] octet;
    reg [2:0] request,ls,ks;
    reg start,test,send;
    reg [31:0] txid,pattern_id;
    reg [26:0] pace;
    always @(posedge tx) begin
       if(trst) begin
          request<=0;ls<=0;ks<=0;start<=0;ack<=0;read_bank<=0;txid<=0;
          test<=0;pace<=0;pattern_id<=0;send<=0;
       end else begin
          request<={request[1:0],pub};ls<={ls[1:0],link};ks<={ks[1:0],!key};
          start<=0;
          if(pace!=0) pace<=pace-1'b1;
          if(done) begin
             if(!test) ack<=request[2];
          end else if(!busy && !start) begin
             if(request[2]!=ack) begin
               read_bank<=bank;txid<=fid;start<=1;test<=0;send<=ls[2] && !ks[2];
             end else if(ks[2] && pace==0 && ls[2]) begin
               test<=1;txid<=pattern_id;pattern_id<=pattern_id+1'b1;
               pace<=125000000;start<=1;send<=1;
             end
          end
          if(!ls[2]) send<=0;
       end
    end
    udp_cam_v8 mac(tx,trst,start,test,txid,busy,done,mac_rd,l,r,octet,en,tap,pair);
    wire tx_en=en && send;
    GTP_ODDR_E1 ethclock(.CLK(tx),.D0(1'b1),.D1(1'b0),.CE(1'b1),.RS(1'b0),.Q(txc));
    GTP_ODDR_E1 ethctl(.CLK(tx),.D0(tx_en),.D1(tx_en),.CE(1'b1),.RS(1'b0),.Q(txctl));
    genvar i;
    generate for(i=0;i<4;i=i+1) begin: ethernet
       GTP_ODDR_E1 ethdata(.CLK(tx),.D0(octet[i]),.D1(octet[i+4]),.CE(1'b1),.RS(1'b0),.Q(txd[i]));
    end endgenerate
    // The original OSV8 packetizer needs memory only for positions
    // 63..1342. Its preamble already asserts en at position 2. Taking the
    // entire en interval gives it unconditional priority for every packet.
    native_preview_v9 preview(
       .tx(tx),.trst(trst),.accept(start && !test),.stream_ok(stream_ok),.fid(txid),
       .mac_live((busy || start) && !test),.mac_bank(read_bank),.mac_owns(en && !test),
       .mac_rd(mac_rd),.bank(store_bank),.rd(rd),.l(l),.r(r),
       .started(started),.reply(reply),.token(token),.owner(owner),
       .pix(pix),.prst(prst),.bars(!key),.rgb({r_out,g_out,b_out}),.de(de_out),
       .hs(hs_out),.vs(vs_out),.live(live),.underflow(underflow),.view_id(display_id));
    GTP_ODDR_E1 video_clock(.CLK(pix),.D0(1'b0),.D1(1'b1),.CE(1'b1),.RS(1'b0),.Q(pix_clk));
    // Preserve 0x38 telemetry. Sticky queue/scan errors inhibit preview
    // health up to the next board reset. No fake image is labelled live.
    reg [2:0] vis,uf,ovl,ovr;
    always @(posedge clk) begin
        if(rst) begin uf<=0;ovl<=0;ovr<=0;end
        else begin
            uf<={uf[1:0],underflow};ovl<={ovl[1:0],overflow[0]};ovr<={ovr[1:0],overflow[1]};
        end
    end
    wire preview_good=vis[2] && !uf[2] && !ovl[2] && !ovr[2];
    always @(posedge clk) if(rst) vis<=0;else vis<={vis[1:0],live};
    assign led={link,found,hd_err,hd_ok,preview_good,stream_ok,cam2_ok,cam1_ok};
    // One short telemetry record per pair. No periodic heartbeat competes with camera events.
    wire ub;
    reg go;
    reg [4:0] left_bytes;
    reg [159:0] record;
    reg [7:0] ch;
    uart_tx_8n2 uart(clk,rst,go,ch,ub,uart_tx);
    always @(posedge clk) begin
       if(rst) begin go<=0;left_bytes<=0;record<=0;ch<=0;end
       else begin
          go<=0;
          if(pair_valid && left_bytes==0) begin
            record<={lost,stale_drops[15:0],pair_dline,pair_dt_cyc,pair_id,4'b0,init_err_flags,led,16'h38a5};
            left_bytes<=20;
          end else if(!ub && !go && left_bytes!=0) begin
            ch<=record[7:0];record<=record>>8;go<=1;left_bytes<=left_bytes-1'b1;
          end
       end
    end
endmodule
