`timescale 1ns/1ps
// Experimental observer only. No source of permission, replacement depth,
// LED control, camera control, backpressure or modification of the certificate.
// Feed the delayed E98 axis stream, never the earlier core confidence bit 0.
// All inputs are synchronous to clk (27 MHz). An accepted result and its
// evidence are valid for ONE cycle following commit, including a final pixel
// accepted on the same edge. UNKNOWN is asserted outside that cycle.
module osr2_light_guard_v19 #(
    parameter integer W=640, H=480
)(
    input wire clk, rst, launch, cancel, commit,
    input wire [63:0] now_tick,
    // Source context at launch, every valid pixel and commit.
    input wire [31:0] pair_id,
    input wire [63:0] capture_tick,
    // Launch-time thresholds from the calibrated certificate generator.
    input wire [15:0] warn_q6, danger_q6,
    input wire valid, first, eol,
    input wire [55:0] axis_data,
    // Independent original certificate context at commit.
    input wire alarm_valid,
    input wire [31:0] alarm_pair,
    input wire [63:0] alarm_capture_tick,
    input wire [1:0] raw_global,
    input wire [9:0] raw_sectors,
    output reg report_valid,
    output reg [3:0] reject,
    output wire [31:0] report_pair,
    output wire [63:0] report_capture_tick, report_commit_tick,
    output wire [1:0] report_global,
    output wire [9:0] report_sectors,
    output wire [15:0] meter_l, meter_r,
    output wire [21:0] sample_sum_l, sample_sum_r,
    output wire meter_dark, dark, dim, glare, stereo_light,
    output wire [18:0] axis_total,
    // Packed little-sector-first, with 16 bits per sector.
    output wire [79:0] axis_counts, warn_counts, danger_counts,
    output wire [4:0] observable, supported, disagreement, unknown,
    output wire frame_unknown
);
    // Production geometry is VGA. Smaller multiples of 20 are for the
    // isolated bench. Bounds below also protect all counter widths.
    localparam GEOMETRY_OK=W>=20 && H>=20 && W<=640 && H<=480 &&
                           W%20==0 && H%20==0;
    localparam integer X0=W/10, Y0=H/10, X1=W-X0, Y1=H-Y0;
    localparam integer AREA=(X1-X0)*(Y1-Y0), SAMPLES=AREA/16;
    localparam integer MIN_HITS=24, MIN_VALID=4096;
    localparam [63:0] MAX_AGE=64'd1350000;
    localparam [3:0] OK=0, ABORTED=1, BAD_LAUNCH=2, BAD_CFG=3,
                     STALE=4, BAD_TAG=5, BAD_RASTER=6, BAD_CODE=7,
                     BAD_COMMIT=8, BAD_ALARM=9, ORPHAN=10;
    reg active, complete, have_previous;
    reg [31:0] owner, previous_id;
    reg [63:0] origin, previous_tick, last_age, end_tick;
    reg [15:0] warn_at, danger_at;
    reg [1:0] alarm_global;
    reg [9:0] alarm_zones;
    reg [9:0] x;
    reg [8:0] y;
    reg [25:0] full_l, full_r;
    reg [17:0] clip_l, clip_r;
    reg [21:0] sub_l, sub_r;
    reg [13:0] low_l, low_r, hot_l, hot_r;
    reg [18:0] axes;
    reg [15:0] hits [0:4], warning [0:4], danger [0:4];
    wire [63:0] initial_age=now_tick-capture_tick, age=now_tick-origin;
    wire [31:0] id_step=pair_id-previous_id;
    wire [63:0] stamp_step=capture_tick-previous_tick;
    wire replay=have_previous && (id_step==0 || id_step[31] ||
                                   stamp_step==0 || stamp_step[63]);
    wire [7:0] confidence=axis_data[55:48];
    wire [15:0] q=axis_data[47:32];
    wire [7:0] l=axis_data[7:0], r=axis_data[15:8];
    wire axis=confidence[0];
    wire bad_code=(q>=6144 && q!=16'hffff) ||
                  (axis && (q==0 || q>=6144 || (confidence & 8'h52)!=8'h42));
    wire in_roi=x>=X0 && x<X1 && y>=Y0 && y<Y1;
    wire subsample=in_roi && x[1:0]==(X0%4) && y[1:0]==(Y0%4);
    wire [2:0] zone=x<W/5 ? 0 : x<2*W/5 ? 1 : x<3*W/5 ? 2 : x<4*W/5 ? 3 : 4;
    wire last=valid && x==W-1 && y==H-1;
    wire bad_raster=complete || first!=(x==0 && y==0) || eol!=(x==W-1);
    wire bad_alarm=!alarm_valid || alarm_pair!=owner || alarm_capture_tick!=origin;
    // Unsigned modular differences allow normal counter wrap and reject
    // a future timestamp, a backwards clock, duplicates and stale replays.
    reg [3:0] failure;
    always @* begin
        failure=OK;
        if(cancel)failure=ABORTED;
        else if(launch)begin
            if(active || valid || commit)failure=BAD_LAUNCH;
            else if(!GEOMETRY_OK || !warn_q6 || warn_q6>danger_q6 ||
                    danger_q6>=6144)failure=BAD_CFG;
            else if(initial_age>MAX_AGE || replay)failure=STALE;
        end else if(active)begin
            if(age>MAX_AGE || age<=last_age)failure=STALE;
            else if((valid || commit) && (pair_id!=owner || capture_tick!=origin))failure=BAD_TAG;
            else if(valid && bad_raster)failure=BAD_RASTER;
            else if(valid && bad_code)failure=BAD_CODE;
            else if(commit && !(complete || last))failure=BAD_COMMIT;
            else if(commit && bad_alarm)failure=BAD_ALARM;
        end else if(valid || commit)failure=ORPHAN;
    end
    integer k;
    always @(posedge clk) begin
        if(rst)begin
            active<=0; complete<=0; have_previous<=0; report_valid<=0; reject<=OK;
            previous_id<=0; previous_tick<=0;
        end else begin
            reject<=failure; report_valid<=0;
            if(failure!=OK)begin
                active<=0; complete<=0;
            end else if(launch)begin
                active<=1; complete<=0; owner<=pair_id; origin<=capture_tick;
                last_age<=initial_age; warn_at<=warn_q6; danger_at<=danger_q6;
                x<=0; y<=0; axes<=0;
                full_l<=0; full_r<=0; clip_l<=0; clip_r<=0;
                sub_l<=0; sub_r<=0; low_l<=0; low_r<=0; hot_l<=0; hot_r<=0;
                for(k=0;k<5;k=k+1)begin
                    hits[k]<=0; warning[k]<=0; danger[k]<=0;
                end
            end else if(active)begin
                last_age<=age;
                if(valid)begin
                    if(last)complete<=1;
                    else if(eol)begin x<=0; y<=y+1'b1; end
                    else x<=x+1'b1;
                    if(in_roi)begin
                        full_l<=full_l+{18'd0,l}; full_r<=full_r+{18'd0,r};
                        if(l>=248)clip_l<=clip_l+1'b1;
                        if(r>=248)clip_r<=clip_r+1'b1;
                    end
                    if(subsample)begin
                        sub_l<=sub_l+{14'd0,l}; sub_r<=sub_r+{14'd0,r};
                        if(l<16)low_l<=low_l+1'b1;
                        if(r<16)low_r<=low_r+1'b1;
                        if(l>=248)hot_l<=hot_l+1'b1;
                        if(r>=248)hot_r<=hot_r+1'b1;
                    end
                    if(axis)begin
                        axes<=axes+1'b1;
                        hits[zone]<=hits[zone]+1'b1;
                        if(q>=warn_at)warning[zone]<=warning[zone]+1'b1;
                        if(q>=danger_at)danger[zone]<=danger[zone]+1'b1;
                    end
                end
                if(commit)begin
                    active<=0; complete<=0; report_valid<=1; end_tick<=now_tick;
                    have_previous<=1; previous_id<=owner; previous_tick<=origin;
                    alarm_global<=raw_global; alarm_zones<=raw_sectors;
                end
            end
        end
    end
    assign report_pair=report_valid ? owner : 0;
    assign report_capture_tick=report_valid ? origin : 0;
    assign report_commit_tick=report_valid ? end_tick : 0;
    assign report_global=report_valid ? alarm_global : 2'b11;
    assign report_sectors=report_valid ? alarm_zones : 10'h3ff;
    assign meter_l=report_valid ? full_l[25:10] : 16'd0;
    assign meter_r=report_valid ? full_r[25:10] : 16'd0;
    assign sample_sum_l=report_valid ? sub_l : 0;
    assign sample_sum_r=report_valid ? sub_r : 0;
    assign meter_dark=report_valid && full_l<AREA*60 && full_r<AREA*60 &&
                      clip_l*32<AREA && clip_r*32<AREA;
    assign dark=report_valid && sub_l<SAMPLES*33 && sub_r<SAMPLES*33;
    assign dim=report_valid && sub_l<SAMPLES*22 && sub_r<SAMPLES*22 &&
               low_l>(13*SAMPLES)/20 && low_r>(13*SAMPLES)/20;
    assign glare=report_valid && (hot_l*8>=SAMPLES || hot_r*8>=SAMPLES);
    // Require usable light in each eye for this observer. This is deliberately
    // separate from the existing host's max(left,right) low-light predicate.
    assign stereo_light=report_valid && sub_l>=SAMPLES*33 && sub_r>=SAMPLES*33 && !glare;
    assign axis_total=report_valid ? axes : 0;
    wire [4:0] raw_warn, raw_danger;
    genvar i;
    generate for(i=0;i<5;i=i+1)begin: sectors
        wire [1:0] vote=report_sectors[i*2+:2];
        assign axis_counts[i*16+:16]=report_valid ? hits[i] : 16'd0;
        assign warn_counts[i*16+:16]=report_valid ? warning[i] : 16'd0;
        assign danger_counts[i*16+:16]=report_valid ? danger[i] : 16'd0;
        assign observable[i]=stereo_light && hits[i]>=MIN_HITS;
        assign raw_warn[i]=vote==1;
        assign raw_danger[i]=vote==2;
        assign supported[i]=observable[i] && ((vote==2 && danger[i]>=MIN_HITS) ||
                                              (vote==1 && warning[i]>=MIN_HITS));
        // The axis mask is a subset of the original voters. A stronger
        // geometric count than the raw vote signals misalignment or corruption.
        assign disagreement[i]=report_valid && ((vote==0 && warning[i]>=MIN_HITS) ||
                               (vote==1 && danger[i]>=MIN_HITS) ||
                               (vote==2 && report_global!=2) || (vote==1 && report_global==0));
        assign unknown[i]=!observable[i] || vote==3 || report_global==3 ||
                          disagreement[i] || (vote!=0 && !supported[i]);
    end endgenerate
    assign frame_unknown=!report_valid || report_global==3 || axes<MIN_VALID || (|unknown) ||
                         (report_global==2 && !(|raw_danger)) ||
                         (report_global==1 && !(|raw_warn));
endmodule
