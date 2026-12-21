// 27 MHz. A committed VGA pair is the only observation accepted by the loop.
// The central 512x384 support has 196608 samples. Raw Y precedes remapping.
// No serial input, host data, Q6 value or object decision can change a register.
module exposure_meter_v10 #(
    parameter integer STREAK=6, QUIET_FRAMES=20,
    parameter integer X0=64, X1=576, Y0=48, Y1=432
)(
    input wire clk,rst,launch,cancel,fire,eol,commit,
    input wire [7:0] l,r,
    input wire [19:0] exposure,
    input wire [9:0] gain,
    input wire permit,
    output reg pause,output wire apply,
    output reg [19:0] next_e,output reg [9:0] next_g,
    output wire [15:0] y_l,y_r,output wire [7:0] sat_l,sat_r,
    output wire [7:0] decision,output reg [7:0] count
);
    localparam integer N=(X1-X0)*(Y1-Y0);
    localparam [19:0] LIMIT=20'd15680; // 980 * 16. Nominal VTS is 984.
    localparam [9:0] MAX_GAIN=10'd248; // Same ceiling as the sensor ROM
    reg [9:0] x,y;
    reg collecting;
    reg [25:0] sum_l,sum_r;
    reg [17:0] clip_l,clip_r,used;
    reg [4:0] under,over;
    reg [7:0] settle;
    wire roi=collecting && x>=X0 && x<X1 && y>=Y0 && y<Y1;
    assign y_l=sum_l[25:10];
    assign y_r=sum_r[25:10];
    assign sat_l=clip_l[17:10];
    assign sat_r=clip_r[17:10];
    wire good=collecting && used==N && !cancel && !launch;
    wire bright=clip_l>=N/8 || clip_r>=N/8 || sum_l>=N*164 || sum_r>=N*164;
    wire dark=sum_l<N*60 && sum_r<N*60 && clip_l<N/32 && clip_r<N/32;
    wire grow=exposure<LIMIT || gain<MAX_GAIN;
    wire shrink=gain>16 || exposure>16;
    wire rise=dark && grow && under>=STREAK-1;
    wire fall=bright && shrink && over>=STREAK-1;
    wire request=good && !settle && permit && (rise || fall) && commit;
    // Bit 7 denotes valid meter support. Bit 6 denotes a requested update.
    assign decision={good,request,bright,dark,settle!=0,!grow,!shrink,permit};
    // This is sampled one tick after commit, with admission already closed.
    // A pending servo correction cancels the request and has priority.
    assign apply=pause && permit && !cancel && !launch;
    wire [20:0] e_up={1'b0,exposure}+{2'b0,exposure[19:1]};
    wire [10:0] g_up={1'b0,gain}+{2'b0,gain[9:1]};
    wire [19:0] e_dn=exposure-((exposure+20'd3)>>2);
    wire [9:0] g_dn=gain-((gain+10'd3)>>2);
    always @(posedge clk)begin
        if(rst || launch || cancel)begin
            x<=0;y<=0;sum_l<=0;sum_r<=0;used<=0;clip_l<=0;clip_r<=0;
            collecting<=!rst && launch && !cancel;
        end else if(commit)begin
            collecting<=0;
        end else if(fire && collecting)begin
            if(eol)begin x<=0;y<=y+1'b1;end
            else x<=x+1'b1;
            if(roi)begin
                sum_l<=sum_l+{18'd0,l};sum_r<=sum_r+{18'd0,r};
                used<=used+1'b1;
                if(l>=248)clip_l<=clip_l+1'b1;
                if(r>=248)clip_r<=clip_r+1'b1;
            end
        end
    end
    always @(posedge clk)begin
        if(rst)begin
            count<=0;under<=0;over<=0;settle<=0;pause<=0;
            next_e<=0;next_g<=0;
        end else begin
            pause<=0;
            if(cancel || !permit)begin under<=0;over<=0;end
            else if(apply)begin
                settle<=QUIET_FRAMES;
                count<=count+1'b1;
            end else if(commit)begin
                if(settle!=0)settle<=settle-1'b1;
                if(!good || settle!=0 || request)begin under<=0;over<=0;end
                else begin
                    under<=dark && grow ? under+1'b1:0;
                    over<=bright && shrink ? over+1'b1:0;
                end
                if(request)begin
                    pause<=1;
                    next_e<=exposure;next_g<=gain;
                    if(rise)begin
                        if(exposure<LIMIT)next_e<=e_up>LIMIT ? LIMIT:e_up[19:0];
                        else next_g<=g_up>MAX_GAIN ? MAX_GAIN:g_up[9:0];
                    end else if(gain>16)next_g<=g_dn<16 ? 10'd16:g_dn;
                    else next_e<=e_dn<16 ? 20'd16:e_dn;
                end
            end
        end
    end
endmodule
