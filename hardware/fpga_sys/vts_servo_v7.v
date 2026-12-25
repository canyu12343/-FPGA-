// Positive dt = left arrives later. Lengthen ONLY the leading eye,
// then explicitly restore its ROM period through the same SCCB master.
// A controller completion means verified readback, never command acceptance.
module vts_servo_v7 #(
    parameter integer NOMINAL = 984, MAX_STEP = 8, STALE_CYC = 5400000
)(
    input wire clk, rst_n, enable, pair_valid, line_ok,
    input wire signed [15:0] dline,
    output reg cmd_valid, cmd_eye, output reg [15:0] cmd_value,
    input wire cmd_ready, cmd_done, cmd_failed,
    output reg locked, fault, output reg [15:0] corrections
);
    localparam TRACK=0, SEND=1, ACK=2, SETTLE=3;
    reg [1:0] state, settle;
    reg [2:0] streak;
    reg [31:0] age;
    reg restoring;
    wire [15:0] magnitude = dline[15] ? -dline : dline;
    wire [15:0] step = magnitude > MAX_STEP ? MAX_STEP : magnitude;
    always @(posedge clk) begin
        if (!rst_n) begin
            state<=TRACK; cmd_valid<=0; cmd_eye<=0; cmd_value<=NOMINAL;
            age<=0; locked<=0; fault<=0; streak<=0; corrections<=0;
            restoring<=0; settle<=0;
        end else begin
            if (pair_valid) age<=0;
            else if (age<STALE_CYC) age<=age+1'b1;
            if (cmd_failed || fault || !enable) begin
                if (cmd_failed || state==ACK || (state==SEND && restoring)) fault<=1;
                cmd_valid<=0; locked<=0; streak<=0; state<=TRACK;
            end else case(state)
                TRACK: begin
                    if (!line_ok || age>=STALE_CYC) begin locked<=0; streak<=0; end
                    else if (pair_valid) begin
                        if (magnitude<=1) begin
                            if (streak<4) streak<=streak+1'b1;
                            if (streak>=3) locked<=1;
                        end else begin
                            locked<=0; streak<=0;
                            cmd_eye<=!dline[15]; cmd_value<=NOMINAL+step;
                            cmd_valid<=1; restoring<=0; state<=SEND;
                        end
                    end
                end
                SEND: if (cmd_ready) begin cmd_valid<=0; state<=ACK; end
                ACK: if (cmd_done) begin
                    if (!restoring) begin
                        restoring<=1; cmd_value<=NOMINAL; cmd_valid<=1; state<=SEND;
                    end else begin
                        corrections<=corrections+1'b1; settle<=2; state<=SETTLE;
                    end
                end
                SETTLE: if (pair_valid) begin
                    settle<=settle-1'b1;
                    if (settle==1) state<=TRACK;
                end
            endcase
        end
    end
endmodule
