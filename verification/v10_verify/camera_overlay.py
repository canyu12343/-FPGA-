"""Reproducible VGA diagnostic overlay on the byte-verified direct build.

Keep production and baseline sources byte identical. Expose the sensor values
only after both readbacks. Register ownership stays in the original SCCB FSM.
"""
from lab_wire import ROOT,read,encode,patch
METER=ROOT/"hardware/pds_board_vga64/contest_v10/exposure_meter_v10.v"

def init(s):
    s=patch(s,"output reg vts_done, vts_failed,", """output reg vts_done, vts_failed,
    input wire ev_apply,input wire [19:0] ev_e,input wire [9:0] ev_g,
    output wire [19:0] locked_e,output wire [9:0] locked_g,""")
    s=patch(s,"reg [7:0]  exp_rb;", """assign locked_e={ae_e0[3:0],ae_e1,ae_e2};
    assign locked_g={ae_g0[1:0],ae_g1};
    reg [7:0]  exp_rb;""")
    s=patch(s,"S_VTS_WAIT   = 5'd24;", "S_VTS_WAIT   = 5'd24, S_MASTER = 5'd25;")
    s=patch(s,"phase <= 4'd4; cur_bus <= 2'd1; sync_step <= 4'd0; st <= S_SYNC_LOAD;",
        "phase <= 4'd4; cur_bus <= 2'd1; sync_step <= 4'd0; st <= S_MASTER;")
    s=patch(s,"S_DONE: begin", """// The last gain byte is available one clock after its transaction.
                S_MASTER: begin
                    if(locked_e>20'd15680){ae_e0,ae_e1,ae_e2}<=24'd15680;
                    else if(locked_e<16){ae_e0,ae_e1,ae_e2}<=24'd16;
                    if(locked_g>10'd248){ae_g0,ae_g1}<=16'd248;
                    else if(locked_g<16){ae_g0,ae_g1}<=16'd16;
                    st<=S_SYNC_LOAD;
                end
                S_DONE: begin""")
    s=patch(s,"if (FRAME_SYNC && vts_valid && vts_ready) begin","""// VTS has priority including its restoration command.
                    if (FRAME_SYNC && ev_apply && vts_ready && !vts_valid &&
                        flip_verified && !err_flags && ev_e>=16 && ev_e<=15680 &&
                        ev_g>=16 && ev_g<=248) begin
                        {ae_e0,ae_e1,ae_e2}<={4'b0,ev_e};
                        {ae_g0,ae_g1}<={6'b0,ev_g};
                        ae_locked<=0; flip_verified<=0; retry_count<=0;
                        phase<=4; sync_step<=0; cur_bus<=1; st<=S_SYNC_LOAD;
                    end else if (FRAME_SYNC && vts_valid && vts_ready) begin""")
    return s

def uart(s):
    s=patch(s,"input wire [63:0] now_tick","""input wire [63:0] now_tick,
    input wire camera_valid,input wire [175:0] camera""")
    s=patch(s,"reg [175:0] reply,stream;","""reg [175:0] reply,stream;
    reg [175:0] camera_slot;
    reg have_camera;""")
    s=patch(s,"start<=0;have_report<=0;have_reply<=0;","start<=0;have_report<=0;have_reply<=0;have_camera<=0;")
    s=patch(s,"stream<=reply;left<=22;tail<=2;out_crc<=16'hffff;have_reply<=0;","""stream<=reply;left<=22;tail<=2;out_crc<=16'hffff;have_reply<=0;
            end else if(have_camera)begin
                stream<=camera_slot;left<=22;tail<=2;out_crc<=16'hffff;have_camera<=0;""")
    return patch(s,"if(sample)begin report<=telemetry;have_report<=1;end","""if(sample)begin report<=telemetry;have_report<=1;end
        if(camera_valid)begin camera_slot<=camera;have_camera<=1;end""")

def core(s):
    s=patch(s,"output wire        loc_frame_error,", """output wire [23:0] loc_details_v10,
    output wire        loc_frame_error,""")
    return patch(s,"wire [19:0] loc_area_u, loc_fg_u;","""wire [19:0] loc_area_u, loc_fg_u;
    assign loc_details_v10={loc_err_u,loc_fg_u};""")

def engine(s):
    s=patch(s,"output wire [31:0] commit_id,commit_start","""output wire [31:0] commit_id,commit_start,
    input wire [19:0] exp_q4,input wire [9:0] gain_q4,input wire meter_permit,
    output wire pause,adjust,output wire [19:0] new_e,output wire [9:0] new_g,
    output wire [87:0] meter_info""")
    s=patch(s,".loc_valid(loc_v),.loc_result_valid", ".loc_details_v10(loc_detail),.loc_valid(loc_v),.loc_result_valid")
    s=patch(s,"wire loc_v,loc_result,loc_bad;", """wire loc_v,loc_result,loc_bad;
    wire [23:0] loc_detail;
    wire [15:0] meter_l,meter_r;
    wire [7:0] sat_l,sat_r,decisions,changes;
    exposure_meter_v10 meter(clk,rst,launch,cancel,fire,eol,commit,raw_l,raw_r,
        exp_q4,gain_q4,meter_permit,pause,adjust,new_e,new_g,
        meter_l,meter_r,sat_l,sat_r,decisions,changes);
    assign meter_info={decisions,changes,loc_detail,sat_r,sat_l,meter_r,meter_l};""")
    return s+"\n"+read(METER)

def top(s):
    s=patch(s,"AE_CYCLES   = 2700000","AE_CYCLES   = 27000000")
    s=patch(s,"ov5640_dual_init_sync #","""wire [19:0] exp_q4,new_e;
    wire [9:0] gain_q4,new_g;
    wire adjust,pause;
    wire [87:0] meter_info;
    ov5640_dual_init_sync #""")
    s=patch(s,".err_flags(init_err_flags)", """.ev_apply(adjust),.ev_e(new_e),.ev_g(new_g),.locked_e(exp_q4),.locked_g(gain_q4),
        .err_flags(init_err_flags)""")
    s=patch(s,"clk,rst,stream_ok,pair_ready,", "clk,rst,stream_ok && !pause,pair_ready,")
    s=patch(s,"committed,commit_id,commit_start);","""committed,commit_id,commit_start,
        exp_q4,gain_q4,stream_ok && vts_ready && !vts_req,pause,adjust,new_e,new_g,meter_info);""")
    s=patch(s,"latency_uart_v9 witness(","""// A54D payload version C1 has a committed frame ID. C0 describes
    // startup / re-lock, has no image payload, and may contain unverified codes.
    wire verified=ae_locked && flip_hw_ok && !init_err_flags;
    wire [31:0] optics={verified,vts_locked,gain_q4,exp_q4};
    wire [87:0] waiting={vts_app,first_addr,first_expected,first_actual,first_bus,retry_count,
        init_err_flags,join_errors,cam1_ok,cam2_ok,init_done,ae_locked,flip_hw_ok,
        vts_locked,vts_fault,vts_req,20'd0};
    wire [175:0] status_cam=committed ?
        {8'hc1,meter_info,optics,commit_id,16'h4da5}:
        {8'hc0,waiting,optics,pair_id,16'h4da5};
    latency_uart_v9 witness(""")
    return patch(s,"committed,commit_id,commit_start,mono_time);",
        "committed,commit_id,commit_start,mono_time,committed || (pair_ready && !stream_ok),status_cam);")

EDITS={"contest_board_v9.v":top,"ov5640_dual_init_sync.v":init,"stereo_vision_top.v":core,
       "contest_path_v9.v":engine,"latency_uart_v9.v":uart}

def overlay(source):
    return {k:encode(fn(read(source/k))) for k,fn in EDITS.items()}

