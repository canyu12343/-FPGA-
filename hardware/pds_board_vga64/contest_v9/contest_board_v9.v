module contest_board_v9 #(
    parameter integer CLK_FREQ    = 27000000,
    parameter integer POR_CYCLES  = 675000,
    parameter integer RST_CYCLES  = 270000,
    parameter integer AE_CYCLES   = 2700000
)(
    input  wire       clk,         // D18 = 27 MHz crystal!
    input  wire       rstn,        // C22
    input  wire       key,         // C23 (hold low for HDMI colour bars only)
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
    wire c1_vs_tog,c2_vs_tog;
    wire [31:0] ok,lost,published,skipped;
    wire [7:0] faults,octet;
    wire [3:0] join_errors;
    wire [1:0] overflow;
    wire booted,boot_failure,live,tx_en;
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
    vts_servo_fine_v9 #(.STALE_CYC(CLK_FREQ/5)) servo(
        .clk(clk),.rst_n(rst_n),.enable(init_done && ae_locked),
        .line_ok(line_ok),.pair_valid(pair_valid),.dt(pair_dt_cyc),.line_left(line_left),.line_right(line_right),
        .cmd_valid(vts_req),.cmd_eye(vts_eye),.cmd_value(vts_value),
        .cmd_ready(vts_ready),.cmd_done(vts_done),.cmd_failed(vts_failed),
        .locked(vts_locked),.fault(vts_fault),.corrections(vts_app));


    reg [22:0] por;
    always @(posedge clk) if(rst) por<=0;else if(!por[22]) por<=por+1'b1;
    assign rstn_out=por>=23'd1350000;
    wire init_rst=rst || !por[22];
    wire hd_ok,hd_err,found,link;
    ms7210_v8 hd(clk,init_rst,hd_scl,hd_sda,hd_ok,hd_err);
    phy_v8 phy(clk,init_rst,mdc,mdio,link,found);
    // Pair descriptor has to wait for the servo's CHECK cycle. Gate the
    // unrounded phase independently of the integer dline diagnostic field.
    reg [1:0] pair_pipe;
    always @(posedge clk)if(rst)pair_pipe<=0;else pair_pipe<={pair_pipe[0],pair_valid};
    wire [31:0] abs_dt=pair_dt_cyc[31] ? (~pair_dt_cyc+32'd1):pair_dt_cyc;
    wire exact_sync=(abs_dt<=line_left && abs_dt<=line_right);
    wire pair_ready=pair_pipe[1];
    wire [2:0] lamps;
    wire stream_ok=exact_sync && init_done && cam1_ok && cam2_ok && vts_locked && line_ok &&
          flip_hw_ok && ae_locked && !vts_fault && !init_err_flags && pair_dline>=-1 && pair_dline<=1;
    contest_path_v9 engine(
        clk,rst,stream_ok,pair_ready,c1_fcnt,c2_fcnt,pair_id,pair_tL,pair_dline,
        mono_time,pair_dt_cyc,line_left,line_right,lamps,
        cam1_pclk,cam2_pclk,cam1_vsync,cam2_vsync,cam1_href,cam2_href,cam1_data,cam2_data,
        c1_vs_tog,c2_vs_tog,overflow,ok,lost,faults,booted,boot_failure,
        tx,trst,link,tx_en,octet,pix,prst,!key,{r_out,g_out,b_out},de_out,hs_out,vs_out,
        live,published,skipped,join_errors);
    GTP_ODDR_E1 ethclock(.CLK(tx),.D0(1'b1),.D1(1'b0),.CE(1'b1),.RS(1'b0),.Q(txc));
    GTP_ODDR_E1 ethctl(.CLK(tx),.D0(tx_en),.D1(tx_en),.CE(1'b1),.RS(1'b0),.Q(txctl));
    genvar i;
    generate for(i=0;i<4;i=i+1) begin: ethernet
       GTP_ODDR_E1 ethdata(.CLK(tx),.D0(octet[i]),.D1(octet[i+4]),.CE(1'b1),.RS(1'b0),.Q(txd[i]));
    end endgenerate
    GTP_ODDR_E1 video_clock(.CLK(pix),.D0(1'b0),.D1(1'b1),.CE(1'b1),.RS(1'b0),.Q(pix_clk));
    // Preserve the diagnostic 0x39 record and flag health explicitly.
    reg [2:0] vis,ovl,ovr;
    always @(posedge clk) begin
        if(rst)begin vis<=0;ovl<=0;ovr<=0;end
        else begin
            vis<={vis[1:0],live};ovl<={ovl[1:0],overflow[0]};ovr<={ovr[1:0],overflow[1]};
        end
    end
    wire preview_good=vis[2] && !ovl[2] && !ovr[2] && skipped==0;
    wire health=stream_ok && booted && !boot_failure && !(|join_errors);
    // 7..3 link, HDMI init error, HDMI configured, preview, depth healthy.
    // 2..0 one-hot range alert. Red+yellow means UNKNOWN. Dark = no calibration.
    assign led={link,hd_err,hd_ok,preview_good,health,lamps};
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
          if(pair_ready && left_bytes==0) begin
            record<={lost,stale_drops[15:0],pair_dline,pair_dt_cyc,pair_id,4'b0,init_err_flags,led,16'h39a5};
            left_bytes<=20;
          end else if(!ub && !go && left_bytes!=0) begin
            ch<=record[7:0];record<=record>>8;go<=1;left_bytes<=left_bytes-1'b1;
          end
       end
    end
endmodule
