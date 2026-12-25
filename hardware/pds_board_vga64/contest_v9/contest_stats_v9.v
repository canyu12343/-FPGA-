// Certificate sampled on the same 27 MHz edge as the terminal UDP block and
// the external three-bit LED state. Delay measurements are unsigned modular
// differences on the common camera clock (well under 2^32 ticks per frame).
// Pixels marked filled or lacking the original median-valid flag never vote.
module contest_stats_v9 #(
    parameter integer W=640,H=480,FB_Q6=1140122,
    parameter integer WARN_MM=1200,DANGER_MM=600,CALIBRATED=0,
    parameter integer MIN_VALID=4096,MIN_HITS=24
)(
    input wire clk,rst,launch,abort_frame,commit,allow,
    input wire [63:0] start_tick,now_tick,
    input wire signed [31:0] dt,input wire [31:0] line_l,line_r,
    input wire valid,first,eol,input wire [15:0] q,input wire [7:0] conf,
    input wire loc_valid,loc_ok,loc_error,loc_found,
    input wire [11:0] x0,y0,x1,y1,
    input wire signed [31:0] xmm,ymm,zmm,
    output wire [511:0] cert,output wire ready,
    output wire [2:0] lamps
);
    localparam [15:0] WARNING=(FB_Q6+WARN_MM-1)/WARN_MM;
    localparam [15:0] DANGER=(FB_Q6+DANGER_MM-1)/DANGER_MM;
    wire coded=q!=0 && q<6144;
    wire reliable=coded && (conf & 8'h12)==8'h02;
    wire alarm_v;
    wire [9:0] sectors;
    wire [1:0] severity;
    wire [2:0] leds;
    obstacle_5sector #(.IMG_W(W),.IMG_H(H),.MIN_VALID_PIX(MIN_VALID)) warn(
        .clk(clk),.rst_n(!rst && !abort_frame),.in_valid(valid),.in_sof(first),.in_eol(eol),
        .in_disp_q4(reliable ? q:16'hffff),.cfg_warn_q4(WARNING),
        .cfg_danger_q4(DANGER),.cfg_min_hits(MIN_HITS[15:0]),
        .out_valid(alarm_v),.out_global_alert(severity),.out_sector_alert(sectors),
        .out_led_ryg(leds));
    reg [63:0] stamp;
    reg [31:0] ticks0,delta,invalid,excluded,loc_age;
    reg [15:0] left_h,right_h,best,bx,by;
    reg [11:0] x,y;
    reg alarm_seen,loc_seen,loc_good,loc_bad,object_seen,depth_started,active;
    reg [11:0] safety;
    reg [2:0] next_leds,held;
    reg [159:0] box;
    reg [31:0] lamp_age;
    wire [31:0] elapsed=now_tick[31:0]-stamp[31:0];
    wire [31:0] alert_age=now_tick[31:0]-ticks0;
    wire [15:0] status={alarm_seen,loc_good,loc_bad,object_seen,safety};
    assign ready=active && depth_started && alarm_seen && loc_seen;
    // 64 bytes in network order. Coordinates describe the FPGA CCL proposal.
    // No metric or alert result is exposed when the optical ID is zero.
    assign cert={stamp,delta,left_h,right_h,loc_age,alert_age,invalid,excluded,
                 best,bx,by,status,box,elapsed};
    assign lamps=(!CALIBRATED || rst) ? 3'b000 :
                 ((!allow || lamp_age>=1350000) ? 3'b110:held);

    always @(posedge clk)begin
        if(rst || !allow || abort_frame)begin held<=3'b110;lamp_age<=1350000;end
        else if(commit && ready)begin
            held<=(alert_age<=1350000) ? next_leds:3'b110;
            lamp_age<=0;
        end else if(lamp_age<1350000)lamp_age<=lamp_age+1'b1;
    end
    always @(posedge clk)begin
        if(rst || launch || abort_frame)begin
            active<=launch && !rst && !abort_frame;
            alarm_seen<=0;loc_seen<=0;loc_good<=0;loc_bad<=0;object_seen<=0;
            depth_started<=0;ticks0<=0;loc_age<=0;invalid<=0;excluded<=0;
            best<=0;bx<=0;by<=0;x<=0;y<=0;box<=0;safety<=12'hfff;next_leds<=3'b110;
            stamp<=start_tick;delta<=dt;left_h<=line_l[15:0];right_h<=line_r[15:0];
        end else if(active)begin
            if(commit)active<=0;
            if(valid)begin
                if(first)begin depth_started<=1;ticks0<=now_tick[31:0];end
                if(!coded)invalid<=invalid+1'b1;
                if(!reliable)excluded<=excluded+1'b1;
                else if(q>best)begin best<=q;bx<={4'd0,x};by<={4'd0,y};end
                if(eol)begin x<=0;y<=y+1'b1;end else x<=x+1'b1;
            end
            if(alarm_v && depth_started)begin
                alarm_seen<=1;
                safety<=CALIBRATED ? {severity,sectors}:12'hfff;
                next_leds<=leds;
            end
            if(loc_valid && depth_started)begin
                loc_seen<=1;loc_age<=elapsed;loc_good<=loc_ok && !loc_error;
                loc_bad<=loc_error;
                object_seen<=loc_ok && !loc_error && loc_found && CALIBRATED;
                if(loc_ok && !loc_error && loc_found && CALIBRATED)
                    box<={4'b0,x0,4'b0,y0,4'b0,x1,4'b0,y1,xmm,ymm,zmm};
            end
        end
    end
endmodule
