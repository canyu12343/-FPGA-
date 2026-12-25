// Streaming on-chip stereo, with real PCLK FIFOs and real grid verification.
// No shortcut, memory replay or external pixel source. Sensor order is fixed
// by the calibration pack before the raw pixels enter rectification.
module contest_path_v9(
    input clk,rst,allow,pair_valid,input [31:0] lseq,rseq,pair_id,
    input [63:0] stamp,input signed [15:0] dline,
    input [63:0] now_tick,input signed [31:0] skew_ticks,
    input [31:0] line_l,line_r,output wire [2:0] lamps,
    input pc1,pc2,vs1,vs2,h1,h2,input [7:0] din1,din2,
    output tv1,tv2,output [1:0] overflow,
    output [31:0] ok,lost,output [7:0] faults,output booted,boot_failure,
    input tx,trst,link,output tx_en,output [7:0] octet,
    input pix,prst,bars,output [23:0] rgb,output de,hs,vs,live,
    output [31:0] published,skipped,output [3:0] join_errors,
    output wire committed,output wire [31:0] commit_id,commit_start
);
    `include "depth_profile.vh"
    localparam W=V9_IMG_W,H=V9_IMG_H;
    wire cr1,cr2,lv,rv,le,re,lb,rb,lp,rp;
    wire [9:0] ly,ry,rd;
    wire [31:0] lf,rf,current_id;
    wire [7:0] a,b;
    reset_v8 rc1(pc1,rst,cr1);
    reset_v8 rc2(pc2,rst,cr2);
    camera_lines_v9 cam_a(pc1,cr1,vs1,h1,din1,tv1,overflow[0],clk,rst,lp,rd,lv,lf,ly,le,lb,a);
    camera_lines_v9 cam_b(pc2,cr2,vs2,h2,din2,tv2,overflow[1],clk,rst,rp,rd,rv,rf,ry,re,rb,b);
    wire [7:0] raw_l=V9_SWAP ? b:a,raw_r=V9_SWAP ? a:b;
    wire rx_valid,rx_sop,rx_eop,ack,installed,grid_error;
    wire [7:0] rx_data,received;
    grid_boot_v9 #(.ROM_FILE(V9_BOOT_PATH),.BYTES(V9_BYTES)) boot(
        clk,rst,ack,installed,grid_error,rx_valid,rx_sop,rx_eop,rx_data,booted,boot_failure,received);

    wire launch,fire,sof,eol,commit,cancel,active;
    wire ready,frame_ready,v,first,last;
    wire [15:0] q,epoch;
    wire [7:0] l,r,confidence;
    wire [31:0] ofid,ocal,admitted,done,drops;
    wire [3:0] reason;
    reg [31:0] count_at_start,drops_at_start;
    reg [63:0] tick;
    wire complete,failed,sending;
    assign committed=commit;
    assign commit_id=current_id;
    assign commit_start=tick[31:0];
    wire [31:0] commits,rejects,overruns;
    wire ticket_ok,ticket_v,ticket_hold;
    wire [31:0] tlseq,trseq,tid,h_left,h_right;
    wire [63:0] tstamp;
    wire signed [15:0] tphase;
    wire signed [31:0] tskew;
    always @(posedge clk) begin
        if(rst)begin count_at_start<=0;drops_at_start<=0;tick<=0;end
        else if(launch)begin count_at_start<=done;drops_at_start<=drops;tick<=tstamp;end
    end
    wire identity_ok=(ofid==current_id && ocal==V9_CALIB_ID && epoch==V9_CFG_EPOCH);
    // One unrectified pair is retained per accepted sample. This is a
    // raster-order tap for display, not a remap-address read.
    localparam RAW_AW=(V9_LOOKAHEAD_Y<=6) ? 14 : ((V9_LOOKAHEAD_Y<=26) ? 15:16);
    wire [RAW_AW:0] raw_peak;
    wire raw_failed,raw_closed,raw_empty,stats_ready;
    wire [15:0] raw_pair;
    wire [511:0] certificate;
    wire loc_v,loc_result,loc_bad;
    wire [3:0] objects;
    wire [11:0] bx0,by0,bx1,by1;
    wire signed [31:0] txmm,tymm,tzmm;
    wire core_done=(done!=count_at_start) && identity_ok && complete && raw_closed && stats_ready;
    wire core_error=raw_failed || drops!=drops_at_start || failed || (|join_errors) ||
                    (v && (!identity_ok || (q>=6144 && q!=16'hffff))) ||
                    (done!=count_at_start && !identity_ok);
    wire free_slot=booted && !boot_failure && frame_ready && !sending && !(|join_errors);
    // Pair metadata must follow the same admission edge on the row reader,
    // statistics and UDP queues. The previous frame may still be retiring.
    pair_boundary_v9 boundary(
        clk,rst,allow && booted && !boot_failure,pair_valid,active,free_slot,
        lseq,rseq,pair_id,stamp,dline,skew_ticks,line_l,line_r,
        ticket_ok,ticket_v,tlseq,trseq,tid,tstamp,tphase,tskew,h_left,h_right,ticket_hold);
    line_pair_v9 rows(
        clk,rst,ticket_ok,ticket_v,tlseq,trseq,tid,tphase,
        lv,rv,lf,rf,ly,ry,le,re,lb,rb,lp,rp,rd,
        free_slot,ready,core_done,core_error,launch,fire,sof,eol,commit,cancel,
        current_id,ok,lost,active,faults);

    stereo_vision_top #(.IMG_W(W),.IMG_H(H),.DMAX(V9_DMAX),.BUF_ROWS(V9_BUF_ROWS),
        .CLK_HZ(27000000),.FRAC(V9_FRAC),.FX_INT(V9_FX_INT),.FY_INT(V9_FY_INT),
        .CX_INT(V9_CX_INT),.CY_INT(V9_CY_INT),.FB_MM_Q4(V9_FB_MM_Q4),
        .ENABLE_V5_CTRL(1),.STRICT_MASK(1),.STRICT_C63(1),
        .WATCHDOG_CYCLES(54000),.FRAME_DEADLINE_CYC(1500000),
        .USE_REMAP_SCHED(1),.LOOKAHEAD_Y(V9_LOOKAHEAD_Y),.LOOKBACK_Y(V9_LOOKBACK_Y),
        .GRID_VERIFY_V9(1),.GRID_CRC32_V9(V9_GRID_CRC32),
        .GRID_ID_V9(V9_CALIB_ID),.GRID_EPOCH_V9(V9_CFG_EPOCH),
        .USE_PLANE_SUB(0),.USE_SWAP_BUF(1),.USE_V6_FB(1),.FB_MODE_II2(0),.USE_ZNCC(1),
        .RJ_FIFO_AW(14)) vision(
        .clk(clk),.rst_n(~rst),.cfg_bypass_remap(1'b0),
        .cam1_vsync(1'b0),.cam1_href(1'b0),.cam2_vsync(1'b0),.cam2_href(1'b0),
        .cam_in_valid(fire),.cam_in_sof(sof),.cam_in_eol(eol),.cam_left_raw(raw_l),.cam_right_raw(raw_r),
        .cfg_warn_q4(16'd640),.cfg_danger_q4(16'd1280),.cfg_min_hits(16'd8),
        .cfg_ccl_d_min(16'd64),.cfg_ccl_d_max(16'd6080),.cfg_ccl_min_area(16'd16),
        .cfg_ccl_iir_en(1'b0),.cfg_ipg_cycles(16'd0),
        .in_frame_id(current_id),.in_cfg_epoch(V9_CFG_EPOCH),.in_calib_id(V9_CALIB_ID),.in_timestamp(tick),
        .in_plane_en(1'b0),.in_plane_a_q16(24'sd0),.in_plane_b_q16(24'sd0),.in_plane_c_q16(32'sd0),
        .in_plane_margin_q4(16'd0),.in_out_ready(1'b1),
        .udp_rx_valid(rx_valid),.udp_rx_sop(rx_sop),.udp_rx_eop(rx_eop),.udp_rx_byte(rx_data),
        .udp_tx_req(1'b0),.udp_lut_ack_req(ack),.frame_ready(frame_ready),.pix_ready(ready),
        .grid_installed_v9(installed),.grid_fault_v9(grid_error),
        .out_frame_id(ofid),.out_calib_id(ocal),.out_cfg_epoch(epoch),.stat_admit_cnt(admitted),
        .stat_drop_cnt(drops),.stat_drop_reason(reason),.stat_done_cnt(done),
        .loc_valid(loc_v),.loc_result_valid(loc_result),.loc_frame_error(loc_bad),
        .loc_obj_valid(objects),.loc_x0(bx0),.loc_y0(by0),.loc_x1(bx1),.loc_y1(by1),
        .loc_x_mm(txmm),.loc_y_mm(tymm),.loc_z_mm(tzmm),
        .out_ref_valid(v),.out_ref_sof(first),.out_ref_eol(last),.out_ref_disp_q6(q),
        .out_ref_luma(l),.out_ref_right_luma(r),.out_ref_conf(confidence),.rj_err_flags(join_errors));

    contest_join_v9 #(.W(W),.H(H),.AW(RAW_AW)) raw_join(
        clk,rst,launch,cancel,commit,fire,sof,eol,{raw_r,raw_l},v,first,last,
        raw_pair,raw_failed,raw_empty,raw_closed,raw_peak);
    contest_stats_v9 #(.W(W),.H(H),.FB_Q6(V9_FB_MM_Q4),.CALIBRATED(V9_WIRE_ID!=0)) monitor(
        clk,rst,launch,cancel,commit,allow,tstamp,now_tick,tskew,h_left,h_right,
        v,first,last,q,confidence,loc_v,loc_result,loc_bad,objects[0],
        bx0,by0,bx1,by1,txmm,tymm,tzmm,certificate,stats_ready,lamps);
    contest_queue_v9 #(.W(W),.H(H),.AW(5),.EPOCH(V9_CFG_EPOCH),.CAL_ID(V9_WIRE_ID),
        .CALIBRATED(V9_WIRE_ID!=0),.SWAP(V9_SWAP)) outq(
        clk,rst,launch,commit,cancel,tid,tphase,v,first,last,{confidence,q,r,l,raw_pair},certificate,
        sending,complete,failed,commits,rejects,overruns,tx,trst,link,tx_en,octet);
    contest_view_v9 preview(clk,rst,launch,commit,cancel,v,l,q,published,skipped,
        pix,prst,bars,rgb,de,hs,vs,live);
endmodule
