// COM9 fine synchronization qualification image for VGA / VTS 984.
// D6 03 diagnostics. The D32 frozen-pair engine never represents live video.
// The key replays the one committed capture. Use reset for a fresh acquisition.
// Keep the V7 image, scripts and its legacy UART decoder unmodified.
module dual_uart_sync_v9 #(
    parameter integer CLK_FREQ    = 27000000,
    parameter integer UART_DIV    = 29,        // ~931,034 baud 8N2 (verified with COM9 CP210x!)
    parameter integer POR_CYCLES  = 675000,
    parameter integer RST_CYCLES  = 270000,
    parameter integer AE_CYCLES   = 2700000,
    parameter integer IMG_W       = 160,
    parameter integer IMG_H       = 120,
    parameter integer DMAX        = 32,
    parameter integer DOWN_FACTOR = 4          // 4: real 640x480->160x120; 1: fast 1:1 sim mode
)(
    input  wire       clk,         // D18 = 27 MHz crystal!
    input  wire       rstn,        // C22
    input  wire       key,         // C23 (press low to trigger frozen-frame D32 Q6 replay!)
    output wire       uart_tx,     // C24
    input  wire       uart_rx,     // B24
    output wire [7:0] led,
    inout  wire [2:0] i2c_scl,
    inout  wire [2:0] i2c_sda,
    input  wire       cam1_pclk,
    input  wire       cam1_href,
    input  wire       cam1_vsync,
    input  wire [7:0] cam1_data,
    output wire       cam1_reset,
    input  wire       cam2_pclk,
    input  wire       cam2_href,
    input  wire       cam2_vsync,
    input  wire [7:0] cam2_data,
    output wire       cam2_reset
);
    reg [2:0] rst_sync;
    always @(posedge clk or negedge rstn) begin
        if (!rstn) rst_sync <= 3'b111;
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
    ov5640_dual_init_sync #(.FRAME_SYNC(1),
        .CLK_FREQ(CLK_FREQ), .POR_CYCLES(POR_CYCLES),
        .RST_CYCLES(RST_CYCLES), .AE_CYCLES(AE_CYCLES)
    ) u_init (
        .clk(clk), .rst(rst || !cam_por[19]),
        .i2c_scl(i2c_scl), .i2c_sda(i2c_sda),
        .cam1_ok(cam1_ok), .cam2_ok(cam2_ok),
        .vsync1(cam1_vsync),.vsync2(cam2_vsync),.flip_verified(flip_hw_ok),
        .first_bad_addr(first_addr),.first_bad_bus(first_bus),.retry_count(retry_count),
        .first_expected(first_expected),.first_actual(first_actual),
        .vts_valid(vts_req),.vts_eye(vts_eye),.vts_value(vts_value),
        .vts_ready(vts_ready),.vts_done(vts_done),.vts_failed(vts_failed),
        .ae_locked(ae_locked), .init_done(init_done),
        .err_flags(init_err_flags)
    );
    // Real HW flip status: true ONLY when both cameras completed ROM v4 init (with 0x3820/0x3821 flip)


    // 2. Dual independent PCLK RGB565->Luma->4x4 Box-Avg Capture BRAMs + Toggle CDC (P3 complete write loop!)
    reg        cap_req_tog;
    wire       c1_cap_done_async, c2_cap_done_async;
    wire       c1_cap_err_async,  c2_cap_err_async;
    wire       c1_vs_tog,         c2_vs_tog;
    wire [15:0] c1_raw_fcnt,      c2_raw_fcnt;
    wire [14:0] rep_raddr;
    wire [7:0]  rep_ly, rep_ry;

    dvp_checked_v9 #(
        .OUT_W(IMG_W), .OUT_H(IMG_H), .DOWN_FACTOR(DOWN_FACTOR)
    ) u_cap_l (
        .pclk(cam1_pclk), .rst_async(rst),
        .vsync(cam1_vsync), .href(cam1_href), .din(cam1_data),
        .cap_req_tog(cap_req_tog), .cap_done_tog(c1_cap_done_async),
        .cap_err_flag(c1_cap_err_async), .vsync_tog(c1_vs_tog), .frame_cnt(c1_raw_fcnt),
        .rd_clk(clk), .rd_addr(rep_raddr), .rd_dout(rep_ly)
    );

    dvp_checked_v9 #(
        .OUT_W(IMG_W), .OUT_H(IMG_H), .DOWN_FACTOR(DOWN_FACTOR)
    ) u_cap_r (
        .pclk(cam2_pclk), .rst_async(rst),
        .vsync(cam2_vsync), .href(cam2_href), .din(cam2_data),
        .cap_req_tog(cap_req_tog), .cap_done_tog(c2_cap_done_async),
        .cap_err_flag(c2_cap_err_async), .vsync_tog(c2_vs_tog), .frame_cnt(c2_raw_fcnt),
        .rd_clk(clk), .rd_addr(rep_raddr), .rd_dout(rep_ry)
    );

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
        .line_ok(line_ok),.pair_valid(pair_valid),.dt(pair_dt_cyc),
        .line_left(line_left),.line_right(line_right),
        .cmd_valid(vts_req),.cmd_eye(vts_eye),.cmd_value(vts_value),
        .cmd_ready(vts_ready),.cmd_done(vts_done),.cmd_failed(vts_failed),
        .locked(vts_locked),.fault(vts_fault),.corrections(vts_app));


    // The servo checks the current pair one cycle after TRACK.
    // Attribute the resulting lock state to that pair, never to its predecessor.
    reg [1:0] pair_stamp;
    reg replay_stamp;
    wire pair_now=pair_stamp[1];
    // pair_id changes before the servo's registered result. Keep a coincident
    // completion pending so it cannot acquire an unqualified pair number.
    wire pair_check=pair_valid || pair_stamp[0];
    wire replay_now=replay_stamp && !pair_check;
    // 3. Synchronized dual-eye atomic freeze-commit FSM + repeated D32 Q6 hardware depth replay!
    reg [2:0] c1_dn_s, c2_dn_s;
    reg [1:0] c1_er_s, c2_er_s;
    reg       cap_in_flight, c1_got, c2_got, frozen_valid, frozen_err;
    reg [31:0] frozen_pair_id, target_pair, drops_start;
    reg [31:0] capture_id;
    reg [27:0] capture_age;
    reg [3:0] auto_replays;
    reg [15:0] replay_cnt;
    reg       key_d1, key_d2, key_d3;
    reg       rep_start_r;

    wire c1_dn_pulse = c1_dn_s[2] ^ c1_dn_s[1];
    wire c2_dn_pulse = c2_dn_s[2] ^ c2_dn_s[1];
    wire key_fall    = key_d3 && !key_d2;

    wire rep_busy, rep_done, rep_ov, rep_osof, rep_oeol;
    wire [7:0]  rep_ol, rep_or, rep_oconf;
    wire [15:0] rep_odisp, rep_crc;
    wire [3:0]  rep_rjerr;

    always @(posedge clk) begin
        if (rst) begin
            c1_dn_s <= 3'd0; c2_dn_s <= 3'd0;
            c1_er_s <= 2'd0; c2_er_s <= 2'd0;
            cap_req_tog <= 1'b0; cap_in_flight <= 1'b0;
            c1_got <= 1'b0; c2_got <= 1'b0;
            frozen_valid <= 1'b0; frozen_err <= 1'b0;
            target_pair<=0; capture_age<=0; drops_start<=0; auto_replays<=0; capture_id<=0; frozen_pair_id <= 32'd0; replay_cnt <= 16'd0;
            key_d1 <= 1'b1; key_d2 <= 1'b1; key_d3 <= 1'b1;
            rep_start_r <= 1'b0;
        end else begin
            c1_dn_s <= {c1_dn_s[1:0], c1_cap_done_async};
            c2_dn_s <= {c2_dn_s[1:0], c2_cap_done_async};
            c1_er_s <= {c1_er_s[0],   c1_cap_err_async};
            c2_er_s <= {c2_er_s[0],   c2_cap_err_async};
            key_d1  <= key;
            key_d2  <= key_d1;
            key_d3  <= key_d2;
            rep_start_r <= 1'b0;

            if (!cap_in_flight && !rep_busy) begin
                // Capture only after the current raw phase and the sensor checks agree.
                if (!frozen_valid && pair_now && init_done && ae_locked && flip_hw_ok && vts_locked && !vts_fault && line_ok && $signed(pair_dline)>=-1 && $signed(pair_dline)<=1) begin
                    target_pair<=pair_id+1'b1;
                    drops_start<=stale_drops;
                    capture_age<=0;
                    cap_req_tog   <= ~cap_req_tog;
                    cap_in_flight <= 1'b1;
                    c1_got        <= 1'b0;
                    c2_got        <= 1'b0;
                end else if (frozen_valid && !rep_start_r && !rep_done && !replay_stamp && (key_fall || (auto_replays!=0 && pair_now))) begin
                    // Space the initial burst across pairs. Key requests an additional run.
                    if (auto_replays!=0) auto_replays<=auto_replays-1'b1;
                    rep_start_r <= 1'b1;
                    replay_cnt  <= replay_cnt + 16'd1;
                end
            end else if (cap_in_flight) begin
                if (capture_age<CLK_FREQ) capture_age<=capture_age+1'b1;
                else frozen_err<=1; // fail closed until both CDC acknowledgements arrive
                if (c1_dn_pulse) c1_got <= 1'b1;
                if (c2_dn_pulse) c2_got <= 1'b1;
                if ((c1_got || c1_dn_pulse) && (c2_got || c2_dn_pulse)) begin
                    cap_in_flight <= 1'b0;
                    if (!c1_er_s[1] && !c2_er_s[1] && capture_age<CLK_FREQ &&
                        init_done && !init_err_flags && flip_hw_ok && vts_locked && !vts_fault && ae_locked && line_ok &&
                        stale_drops==drops_start && pair_id==target_pair) begin
                        capture_id<=capture_id+1'b1; auto_replays<=14;
                        frozen_valid   <= 1'b1;
                        frozen_err     <= 1'b0;
                        frozen_pair_id <= target_pair;
                        rep_start_r    <= 1'b1; // Auto-run first hardware depth replay immediately upon commit!
                        replay_cnt     <= replay_cnt + 16'd1;
                    end else begin
                        frozen_valid <= 1'b0;
                        frozen_err   <= 1'b1;
                    end
                end
            end
        end
    end

    uart_depth_replay_v6 #(.IMG_W(IMG_W), .IMG_H(IMG_H), .DMAX(DMAX), .FRAC(6)) u_rep (
        .clk(clk), .rst_n(rst_n),
        .replay_start(rep_start_r), .replay_busy(rep_busy), .replay_done(rep_done),
        .fb_raddr(rep_raddr), .fb_left_y(rep_ly), .fb_right_y(rep_ry),
        .out_valid(rep_ov), .out_sof(rep_osof), .out_eol(rep_oeol),
        .out_left_y(rep_ol), .out_right_y(rep_or), .out_disp_q6(rep_odisp),
        .out_conf(rep_oconf), .out_frame_crc(rep_crc), .out_rjoin_err(rep_rjerr)
    );

    // 4. Snapshot only completed replays. The final joined pixel and CRC
    // have committed when replay_done arrives. Count it, then tag the next edge.
    reg [23:0] hb_cnt;
    wire tx_overflow;
    reg [15:0] done_count,points;
    wire [15:0] crc_l,crc_r;
    crc16_ccitt left_crc(.clk(clk),.rst_n(rst_n),.clr(rep_start_r),.valid(rep_ov),
                          .data_byte(rep_ol),.crc_out(crc_l),.crc_next());
    crc16_ccitt right_crc(.clk(clk),.rst_n(rst_n),.clr(rep_start_r),.valid(rep_ov),
                           .data_byte(rep_or),.crc_out(crc_r),.crc_next());
    always @(posedge clk)begin
        if(rst)begin
            points<=0;done_count<=0;pair_stamp<=0;replay_stamp<=0;hb_cnt<=0;
        end else begin
            pair_stamp<={pair_stamp[0],pair_valid};
            replay_stamp<=rep_done || (replay_stamp && pair_check);
            hb_cnt<=hb_cnt+1'b1;
            if(rep_start_r)points<=0;
            if(rep_ov)points<=points+1'b1;
            if(rep_done)done_count<=done_count+1'b1;
        end
    end
    wire [7:0] flags={rep_busy,(rep_rjerr!=0),init_done,flip_hw_ok,
                      ae_locked,(init_err_flags!=0),cam2_ok,cam1_ok};
    wire [6:0] status={frozen_err,frozen_valid,vts_fault,vts_locked,line_ok,first_bus};
    wire [383:0] payload={crc_r,crc_l,rep_crc,points,done_count,replay_cnt,capture_id,frozen_pair_id,
                           first_actual,first_expected,first_addr,vts_app,line_right[15:0],line_left[15:0],
                           stale_drops,c2_fcnt[15:0],c1_fcnt[15:0],pair_dline,pair_dt_cyc,pair_id};
    diag_uart_v9 #(.UART_DIV(UART_DIV)) diag_tx(
        .clk(clk),.rst(rst),.pair_event(pair_now),.replay_event(replay_now),
        .payload(payload),.flags(flags),.diag({retry_count,init_err_flags}),.status(status),
        .uart_tx(uart_tx),.overflow(tx_overflow));
    assign led={hb_cnt[23],rep_busy,flip_hw_ok,ae_locked,
                (tx_overflow || vts_fault || (init_err_flags!=0)),vts_locked,cam2_ok,cam1_ok};
endmodule
