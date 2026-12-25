// VGA-only, calibrated remap scheduler. Retain the global lookback guard.
// The synchronous 480 x 9 ROM comes from the exact paired Q12.4 grid.
// Each entry is a prefix maximum of all legal source y+1 reads and y.
// A registered query points at a *committed* line, including both eyes.
// cfg_lookahead_y is an optional conservative floor (fixed wait in tests).
module optic_schedule_v10 #(
    parameter integer IMG_W=640, IMG_H=480, BUF_ROWS=64,
    parameter integer LOOKAHEAD_Y=1, LOOKBACK_Y=0
)(
    input wire clk,rst_n,flush,wr_valid,wr_sof,wr_eol,
    input wire [11:0] cfg_lookahead_y,
    input wire qry_ready,
    output reg qry_valid,qry_sof,qry_eol,
    output reg [11:0] qry_x,qry_y,
    output wire sched_busy,sched_can_admit_wr,wr_window_ok
);
    `include "depth_profile.vh"
    (* syn_romstyle="block_rom" *) reg [8:0] limit[0:479];
    initial $readmemh(V9_SCAN_PATH,limit);
    reg [8:0] required;
    reg [9:0] wx,qx;
    reg [8:0] qy;
    reg [9:0] committed;
    reg active;
    wire [12:0] full_limit={4'd0,qy}+LOOKAHEAD_Y;
    wire [8:0] ceiling=(full_limit>=IMG_H) ? IMG_H-1 : full_limit[8:0];
    wire [12:0] override_y={4'd0,qy}+{1'b0,cfg_lookahead_y};
    // Invalid entries never shorten the proven fixed delay.
    wire [8:0] safe=(required>=qy && required<=ceiling) ? required : ceiling;
    wire [8:0] floor_y=override_y>=ceiling ? ceiling : override_y[8:0];
    wire [8:0] target=(floor_y>safe) ? floor_y:safe;
    wire final_column=qx==IMG_W-1;
    wire final_line=qy==IMG_H-1;
    wire issue=active && qry_ready && committed>{1'b0,target};
    wire step=issue && final_column;
    // Pre-read row y+1 only on a successful EOL, not when stalled at x=639.
    wire [8:0] addr=(!rst_n || flush || !active || (step && final_line)) ? 9'd0 :
                    step ? (qy+9'd1) : qy;
    always @(posedge clk)required<=limit[addr];
    wire [10:0] keep=(qy>LOOKBACK_Y) ? qy-LOOKBACK_Y:0;
    wire [10:0] stop_at=keep+BUF_ROWS-2;
    assign sched_busy=active;
    assign sched_can_admit_wr=!active;
    assign wr_window_ok=!active || ({1'b0,committed}<stop_at);

    always @(posedge clk)begin
        if(!rst_n || flush)begin
            wx<=0;committed<=0;active<=0;
            qx<=0;qy<=0;qry_x<=0;qry_y<=0;
            qry_valid<=0;qry_sof<=0;qry_eol<=0;
        end else begin
            if(wr_valid && wr_sof && !active)begin
                wx<=1;committed<=0;active<=1;qx<=0;qy<=0;
            end else if(wr_valid && active && committed<IMG_H)begin
                if(wr_eol || wx==IMG_W-1)begin
                    wx<=0;committed<=committed+1'b1;
                end else wx<=wx+1'b1;
            end
            qry_valid<=issue;
            qry_sof<=issue && qx==0 && qy==0;
            qry_eol<=issue && final_column;
            if(issue)begin
                qry_x<={2'd0,qx};
                qry_y<={3'd0,qy};
                if(final_column)begin
                    qx<=0;
                    if(final_line)begin qy<=0;active<=0;end
                    else qy<=qy+1'b1;
                end else qx<=qx+1'b1;
            end
        end
    end
endmodule
