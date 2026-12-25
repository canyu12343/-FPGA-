// For the audited 640x480 / 984 VTS mode only. Each VTS code changes the
// observed period by about half an HREF. Use unrounded common-clock skew.
// Do not use this conversion for uncharacterized sensor modes.
//
// Positive dt = left later -> extend the earlier (right) camera's next frame.
// Every command, including restoration, must receive the SCCB readback ACK.
// There is at most one outstanding command. LOCK requires four in-band pairs.
module vts_servo_fine_v9 #(
    parameter integer NOMINAL=984, MAX_STEP=8,
    parameter integer STALE_CYC=5400000, COMMAND_CYC=10800000
)(
    input wire clk,rst_n,enable,pair_valid,line_ok,
    input wire signed [31:0] dt,
    input wire [31:0] line_left,line_right,
    output reg cmd_valid,cmd_eye,
    output reg [15:0] cmd_value,
    input wire cmd_ready,cmd_done,cmd_failed,
    output wire locked,output reg fault,output reg [15:0] corrections
);
    localparam TRACK=3'd0,CHECK=3'd1,STEP=3'd2,SEND=3'd3,ACK=3'd4,SETTLE=3'd5;
    reg [2:0] state,streak;
    reg [1:0] settle;
    reg holding,restore;
    reg [31:0] age,command_age;
    reg [18:0] error_ticks;
    reg [16:0] lines;
    reg [21:0] residual;
    reg [7:0] count;
    wire [31:0] magnitude=dt[31] ? (~dt+32'd1) : dt;
    wire sane=line_ok && line_left>=16 && line_right>=16 &&
              line_left<65536 && line_right<65536 && magnitude<524288;
    wire stale=age>=STALE_CYC;
    wire in_command=state==SEND || state==ACK;
    // H is the mean of the two measured HREF periods. Acquire at |dt|<=5H/16.
    // Once tracking, tolerate jitter up to 7H/16. Maximum quantization is H/4.
    wire [23:0] a32={error_ticks,5'b0};
    wire [23:0] five=({7'd0,lines}<<2)+{7'd0,lines};
    wire [23:0] seven=({7'd0,lines}<<3)-{7'd0,lines};
    wire within_gate=(a32<=(holding ? seven:five));
    assign locked=holding && rst_n && enable && !fault && !cmd_failed && !stale && line_ok;
    always @(posedge clk)begin
        if(!rst_n)begin
            state<=TRACK;holding<=0;streak<=0;settle<=0;restore<=0;
            age<=0;command_age<=0;cmd_valid<=0;cmd_value<=NOMINAL;cmd_eye<=0;
            error_ticks<=0;lines<=0;residual<=0;count<=0;fault<=0;corrections<=0;
        end else begin
            if(pair_valid)age<=0;else if(!stale)age<=age+1'b1;
            if(!in_command)command_age<=0;else if(command_age<COMMAND_CYC)command_age<=command_age+1'b1;
            if(cmd_failed || fault || !enable || (in_command && command_age>=COMMAND_CYC))begin
                if(cmd_failed || in_command)fault<=1;
                holding<=0;streak<=0;cmd_valid<=0;restore<=0;state<=TRACK;
            end else case(state)
                TRACK:begin
                    if(stale || !line_ok)begin holding<=0;streak<=0;end
                    if(pair_valid)begin
                        if(!sane)begin holding<=0;streak<=0;end
                        else begin
                            error_ticks<=magnitude[18:0];
                            lines<={1'b0,line_left[15:0]}+{1'b0,line_right[15:0]};
                            cmd_eye<=!dt[31];state<=CHECK;
                        end
                    end
                end
                CHECK:begin
                    if(!line_ok || pair_valid)begin holding<=0;streak<=0;state<=TRACK;end
                    else if(within_gate)begin
                        if(streak<4)streak<=streak+1'b1;
                        if(streak>=3)holding<=1;
                        state<=TRACK;
                    end else begin
                        holding<=0;streak<=0;restore<=0;count<=0;
                        // round(4*abs(dt)/(left+right)). Saturate to MAX_STEP
                        // without a hardware divider or any pixel-path latency.
                        residual<={1'b0,error_ticks,2'b0}+{6'd0,lines[16:1]};
                        state<=STEP;
                    end
                end
                STEP:begin
                    if(!line_ok || pair_valid || stale)begin state<=TRACK;end
                    else if(count<MAX_STEP && residual>={5'd0,lines})begin
                        residual<=residual-{5'd0,lines};count<=count+1'b1;
                    end else begin
                        cmd_valid<=1;cmd_value<=NOMINAL+(count==0 ? 8'd1:count);
                        state<=SEND;
                    end
                end
                SEND: if(cmd_ready)begin cmd_valid<=0;state<=ACK;end
                ACK: if(cmd_done)begin
                    if(!restore)begin
                        restore<=1;cmd_value<=NOMINAL;cmd_valid<=1;state<=SEND;
                    end else begin
                        corrections<=corrections+1'b1;restore<=0;settle<=2;state<=SETTLE;
                    end
                end
                SETTLE: if(pair_valid)begin
                    settle<=settle-1'b1;if(settle==1)state<=TRACK;
                end
                default:begin fault<=1;holding<=0;cmd_valid<=0;state<=TRACK;end
            endcase
        end
    end
endmodule

