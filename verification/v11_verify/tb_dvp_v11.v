// Oscillators, link, sensor configuration and settled exposure are inputs.
// The same released PLL reset logic, timestamps, VTS, pixel path and video
// readout as the board are inserted from the active top by preview_build.py.
module tb_dvp_v11(
    input clk,tx,pix,rstn,cam1_pclk,cam2_pclk,
    input cam1_href,cam2_href,cam1_vsync,cam2_vsync,
    input [7:0] cam1_data,cam2_data,
    output [63:0] o_mono_time,o_pair_tL,o_pair_tR,
    output [31:0] o_pair_id,o_c1_fcnt,o_c2_fcnt,o_line_left,o_line_right,o_commit_id,o_ok,o_lost,o_published,o_skipped,
    output [31:0] o_pair_dt_cyc,o_loc_hash,o_component_count,
    output o_pair_ready,o_vts_locked,o_committed,o_live,o_tx_en,o_hs_out,o_vs_out,o_de_out,
    output [7:0] o_octet,o_r_out,o_g_out,o_b_out,o_faults,
    output [2:0] o_lamps,
    output [15:0] err,raw_peak,cam_peak,
    output [5:0] occupancy,
    output [31:0] admitted_id,drop_count,queue_rejects,
    output [3:0] drop_reason,
    output launch,abort_frame,ticket,fire,depth,
    output [15:0] raw_in,raw_out
);
    localparam CLK_FREQ=27000000;
    wire locked=1,link=1,key=1;
    wire cam1_ok=1,cam2_ok=1,init_done=1,ae_locked=1,flip_hw_ok=1;
    wire [3:0] init_err_flags=0;
    wire vts_ready=1,vts_done=0,vts_failed=0;
    wire [19:0] exp_q4=4096;
    wire [9:0] gain_q4=32;
    wire [7:0] r_out,g_out,b_out;
    wire hs_out,vs_out,de_out;
    // INSERT_BOARD_FRAGMENTS
    assign o_mono_time=mono_time;
    assign o_pair_tL=pair_tL;
    assign o_pair_tR=pair_tR;
    assign o_pair_id=pair_id;
    assign o_c1_fcnt=c1_fcnt;
    assign o_c2_fcnt=c2_fcnt;
    assign o_line_left=line_left;
    assign o_line_right=line_right;
    assign o_commit_id=commit_id;
    assign o_ok=ok;
    assign o_lost=lost;
    assign o_published=published;
    assign o_skipped=skipped;
    assign o_pair_dt_cyc=pair_dt_cyc;
    wire [31:0] loc_hash,component_count;
    assign o_loc_hash=loc_hash;
    assign o_component_count=component_count;
    assign o_pair_ready=pair_ready;
    assign o_vts_locked=vts_locked;
    assign o_committed=committed;
    assign o_live=live;
    assign o_tx_en=tx_en;
    assign o_hs_out=hs_out;
    assign o_vs_out=vs_out;
    assign o_de_out=de_out;
    assign o_octet=octet;
    assign o_r_out=r_out;
    assign o_g_out=g_out;
    assign o_b_out=b_out;
    assign o_faults=faults;
    assign o_lamps=lamps;

    assign err={boot_failure,vts_fault,vts_req,adjust,pause,overflow,join_errors,
                engine.raw_failed,engine.failed,|engine.overruns,|engine.rejects,|stale_drops};
    wire [4:0] f1=engine.cam_a.wp-engine.cam_a.rp;
    wire [4:0] f2=engine.cam_b.wp-engine.cam_b.rp;
    assign cam_peak={3'd0,f1,3'd0,f2};
    assign raw_peak=engine.raw_peak;
    assign occupancy=engine.outq.wp-engine.outq.rp;
    assign loc_hash=engine.stat_crc;
    assign component_count={12'b0,engine.regions};
    assign admitted_id=engine.tid;
    assign drop_count=engine.drops;
    assign drop_reason=engine.reason;
    assign queue_rejects=engine.rejects;
    assign launch=engine.launch;
    assign abort_frame=engine.cancel;
    assign ticket=engine.ticket_hold;
    assign fire=engine.fire;
    assign depth=engine.v;
    assign raw_in={engine.raw_r,engine.raw_l};
    assign raw_out=engine.raw_pair;
endmodule
