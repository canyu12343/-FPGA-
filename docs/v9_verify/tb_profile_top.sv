
`timescale 1ns/1ps
module tb_profile_top;
    `include "rectified_params.vh"
    localparam W=V9_IMG_W,H=V9_IMG_H;
    reg clk=0, rst_n=0, rx=0, sop=0, eop=0;
    reg [7:0] d=0;
    reg [7:0] bytes[0:801];
    reg [81:0] gold[0:W*H-1];
    reg v=0,sof=0,eol=0,bypass=0,rdy=1;
    reg [7:0] l=0,r=0;
    reg [31:0] cal=V9_CALIB_ID,fid=40;
    reg [15:0] ep=V9_CFG_EPOCH;
    wire installed,fault,committed,admit,prdy,ack;
    wire [31:0] ofid,ocal,admitted,done,drops;
    wire [15:0] oep;
    wire [3:0] reason;
    always #5 clk=~clk;
    stereo_vision_top #(.IMG_W(W),.IMG_H(H),.DMAX(V9_DMAX),.BUF_ROWS(V9_BUF_ROWS),
        .FRAC(V9_FRAC),.FX_INT(V9_FX_INT),.FY_INT(V9_FY_INT),.CX_INT(V9_CX_INT),.CY_INT(V9_CY_INT),
        .FB_MM_Q4(V9_FB_MM_Q4),.ENABLE_V5_CTRL(1),.STRICT_MASK(1),
        .WATCHDOG_CYCLES(3500),.USE_REMAP_SCHED(1),.LOOKAHEAD_Y(V9_LOOKAHEAD_Y),
        .LOOKBACK_Y(V9_LOOKBACK_Y),.GRID_VERIFY_V9(1),.GRID_CRC32_V9(V9_GRID_CRC32),
        .GRID_ID_V9(V9_CALIB_ID),.GRID_EPOCH_V9(V9_CFG_EPOCH),
        .USE_PLANE_SUB(0),.USE_SWAP_BUF(1),.USE_V6_FB(1),.FB_MODE_II2(0),.USE_ZNCC(0)
    ) dut(
        .clk(clk),.rst_n(rst_n),.cfg_bypass_remap(bypass),
        .cam1_vsync(1'b0),.cam1_href(1'b0),.cam2_vsync(1'b0),.cam2_href(1'b0),
        .cam_in_valid(v),.cam_in_sof(sof),.cam_in_eol(eol),.cam_left_raw(l),.cam_right_raw(r),
        .cfg_warn_q4(16'd640),.cfg_danger_q4(16'd1280),.cfg_min_hits(16'd8),
        .cfg_ccl_d_min(16'd64),.cfg_ccl_d_max(16'd2048),.cfg_ccl_min_area(16'd16),
        .cfg_ccl_iir_en(1'b0),.cfg_ipg_cycles(16'd0),
        .in_frame_id(fid),.in_cfg_epoch(ep),.in_calib_id(cal),.in_timestamp(64'd100),
        .in_plane_en(1'b0),.in_plane_a_q16(24'sd0),.in_plane_b_q16(24'sd0),.in_plane_c_q16(32'sd0),
        .in_plane_margin_q4(16'd0),.in_out_ready(rdy),
        .udp_rx_valid(rx),.udp_rx_sop(sop),.udp_rx_eop(eop),.udp_rx_byte(d),
        .udp_tx_req(1'b0),.udp_lut_ack_req(ack),.frame_ready(admit),.pix_ready(prdy),
        .grid_installed_v9(installed),.grid_fault_v9(fault),.grid_committed_v9(committed),
        .out_frame_id(ofid),.out_calib_id(ocal),.out_cfg_epoch(oep),.stat_admit_cnt(admitted),
        .stat_drop_cnt(drops),.stat_drop_reason(reason),.stat_done_cnt(done));
    integer commits=0,acks=0,go=0,cycles=0,received=0,firsts=0,cols=0,pix=0;
    always @(posedge clk)begin
        cycles=cycles+1;
        if(cycles>60000)$fatal(1,"timeout a=%d d=%d drop=%d rect=%d busy=%b cred=%b%b%b%b c=%d",
              admitted,done,drops,received,dut.sched_busy_u,dut.cr_post_done,dut.cr_fill_done,
              dut.cr_ccl_done,dut.cr_obs_done,commits);
        if(rst_n)begin
            if(dut.wd_flush_pulse)$display("flush cyc=%0d dropped=%0d",cycles,drops);
            if(committed)commits=commits+1;
            if(ack)acks=acks+1;
            if(dut.grid_node_wr && (dut.sched_busy_u || dut.frame_admit_busy || dut.cam_open || dut.awaiting_rect_sof))
                $fatal(1,"in-flight write");
            if(dut.st_in_v)begin
                if(!go || received>=W*H)$fatal(1,"unexpected pixel");
                if(dut.st_in_sof!==(received==0) || dut.st_in_eol!==((received%W)==W-1))
                    $fatal(1,"SOF/EOL mismatch %0d",received);
                if({dut.rm_r_rect_v,dut.rm_l_rect_v,dut.rm_rdata,dut.rm_ldata}!==gold[received][81:64])
                    $fatal(1,"remap mismatch %0d",received);
                received=received+1;
                if(dut.st_in_sof)firsts=firsts+1;
            end
            if(dut.cam_wr_accept && go)pix=pix+1;
            if(fault)$fatal(1,"grid fault");
        end
    end
    task automatic upload;
        integer i;
        begin
            for(i=0;i<802;i=i+1)begin
                @(negedge clk);rx=1;sop=(i==0);eop=(i==801);d=bytes[i];
            end
            @(negedge clk);rx=0;sop=0;eop=0;
            wait(ack===1'b1);@(negedge clk);
            if(committed || dut.grid_node_wr)$fatal(1,"chunk ACK mistaken for installation");
            repeat(6)@(negedge clk);
        end
    endtask
    task automatic camera(input integer first,input integer length);
        integer i,x,y;
        begin
            for(i=first;i<first+length;i=i+1)begin
                @(negedge clk);
                x=i%W;y=i/W;v=1;sof=(i==0);eol=(x==W-1);
                l=37*x+73*y+((x*y)%113);r=l+31;
                #1;
                while(prdy!==1'b1)begin @(negedge clk);#1;end
            end
            @(negedge clk);v=0;sof=0;eol=0;
        end
    endtask
    initial begin
        $readmemh("cal.hex",bytes);$readmemh("expected.hex",gold);
        repeat(4)@(negedge clk);rst_n=1;
        v=1;sof=1;repeat(2)@(negedge clk);
        if(prdy || admit || dut.sched_busy_u || installed)$fatal(1,"boot admitted");
        v=0;sof=0;
        upload;
        wait(commits==1);@(negedge clk);
        if(admit!==1'b1 || !installed)$fatal(1,"install not visible");
        v=1;sof=1;
        cal=V9_CALIB_ID^1;@(negedge clk);if(admit || prdy)$fatal(1,"calibration id mismatch");
        cal=V9_CALIB_ID;ep=V9_CFG_EPOCH+256;@(negedge clk);if(admit || prdy)$fatal(1,"epoch alias");
        ep=V9_CFG_EPOCH;bypass=1;@(negedge clk);if(admit || prdy)$fatal(1,"bypass admitted");
        bypass=0;v=1;sof=0;@(negedge clk);if(prdy || dut.sched_busy_u)$fatal(1,"stray tail admitted");
        v=0;
        // Lost raw camera frame before remap query row 0. Must not deadlock.
        camera(0,47);
        wait(drops==1);repeat(15)@(negedge clk);
        if(!admit || reason[3:2]!==2'b11 || admitted!==0 || drops!==1 || dut.out_generation_id!==1)$fatal(1,"warm-up watchdog");
        fid=71;go=1;camera(0,W);
        cal=0;ep=0;fid=72;bypass=1;
        upload;
        if(commits!=1 || admit || !dut.awaiting_rect_sof)$fatal(1,"reload while reserved");
        fork
            camera(W,W*(H-1));
            begin
                wait(dut.sched_qry_v && dut.sched_qry_sof);
                @(negedge clk);rdy=0;
                repeat(24)@(negedge clk);
                if(firsts!=1 || ofid!==71 || oep!==V9_CFG_EPOCH || ocal!==V9_CALIB_ID)
                    $fatal(1,"reserved SOF failed under late backpressure");
                rdy=1;
            end
        join
        cal=V9_CALIB_ID;ep=V9_CFG_EPOCH;bypass=0;
        wait(commits==2);@(negedge clk);
        if(pix!=W*H || received!=W*H || admitted!==1 || drops!==1 || done!==1 ||
            !admit || acks!=2 || firsts!=1 || dut.rm_l_miss_u!==0 || dut.rm_r_miss_u!==0)
            $fatal(1,"summary pix=%0d received=%0d drop=%0d admitted=%0d done=%0d",pix,received,drops,admitted,done);
        $display("PASS calibrated top pix=%0d remap=%0d commits=%0d watchdog=%0d desc=1 stall=1 done=%0d",
                 pix,received,commits,drops,done);
        $finish;
    end
endmodule
