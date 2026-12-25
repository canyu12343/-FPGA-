// Match two independently committed line queues against the same common-clock
// timestamp descriptor. Never align cameras by taking the next two SOFs.
// The receiving stereo pipeline must reject an incomplete prefix by watchdog.
module line_pair_v9 #(parameter W=640,H=480,parameter TIMEOUT=1620000)(
    input clk,rst,allow,pair_valid,
    input [31:0] left_seq,right_seq,pair_id,
    input signed [15:0] dline,
    input lv,rv,input [31:0] lf,rf,input [9:0] ly,ry,input le,re,lb,rb,
    output wire pop_l,pop_r,output wire [9:0] rd,
    input core_available,ready,core_done,core_error,
    output wire launch,fire,sof,eol,commit,abort_frame,
    output reg [31:0] current_id,accepted,dropped,
    output reg active,output reg [7:0] fault
);
    reg [31:0] lref,rref,age;
    reg [9:0] x,y;
    reg sent,retired,drained;
    wire [31:0] lag_l=(active ? lref : left_seq)-lf;
    wire [31:0] lag_r=(active ? rref : right_seq)-rf;
    wire old_l=lag_l!=0 && !lag_l[31];
    wire old_r=lag_r!=0 && !lag_r[31];
    wire at_start=!sent && x==0 && y==0;
    wire both=lv && rv && !(at_start && (old_l || old_r));
    wire id_ok=lf==lref && rf==rref;
    wire terminal=le && re && ly==H && ry==H;
    wire malformed=both && !retired && (!id_ok || lb || rb ||
                              (sent ? !terminal : (le || re || ly!=y || ry!=y)));
    wire next_event=pair_valid && active;
    wire timed_out=age>=TIMEOUT;
    wire match=allow && dline>=-2 && dline<=2;
    assign launch=!rst && !active && pair_valid && match && core_available;
    assign abort_frame=active && (!allow || malformed || timed_out || next_event || core_error);
    assign commit=active && retired && drained && !abort_frame;
    wire current=active && !sent && both && !abort_frame;
    // SOF is a property of the offered sample even before a ready handshake.
    assign sof=current && x==0 && y==0;
    assign eol=current && x==W-1;
    assign fire=current && ready;
    assign rd=fire ? (eol ? 10'd0 : x+1'b1) : x;
    wire pop_end=active && sent && !retired && both && !abort_frame;
    wire pop_line=(fire && eol) || pop_end;
    // While waiting for the other camera, retain rows of the current exposure.
    // Consume older frames and unpaired suffixes only. Counters wrap modulo 2^32.
    reg skip_l,skip_r;
    reg [31:0] skip_l_id,skip_r_id;
    assign pop_l=pop_line || (lv && ((!active && (!allow || (skip_l && lf==skip_l_id))) ||
                                    ((!active || at_start) && old_l)));
    assign pop_r=pop_line || (rv && ((!active && (!allow || (skip_r && rf==skip_r_id))) ||
                                    ((!active || at_start) && old_r)));
    always @(posedge clk) begin
        if(rst || launch)begin skip_l<=0;skip_r<=0;skip_l_id<=0;skip_r_id<=0;end
        else if(pair_valid || abort_frame)begin
            skip_l<=1;skip_r<=1;
            skip_l_id<=pair_valid ? left_seq : lref;
            skip_r_id<=pair_valid ? right_seq : rref;
        end
    end
    always @(posedge clk) begin
        if(rst) begin
            active<=0;accepted<=0;dropped<=0;age<=0;fault<=0;
            x<=0;y<=0;retired<=0;drained<=0;sent<=0;
            lref<=0;rref<=0;current_id<=0;
        end else if(active) begin
            age<=age+1'b1;
            if(core_done) drained<=1;
            if(pop_end) retired<=1;
            if(abort_frame || commit) begin
                active<=0;x<=0;y<=0;
                if(commit) accepted<=accepted+1'b1;
                else begin
                    // A premature new descriptor is also skipped, never reused.
                    dropped<=dropped+1'b1+next_event;
                    fault<=fault|{1'b0,core_error,timed_out,next_event,malformed,!allow,2'b0};
                end
            end else if(fire) begin
                if(eol) begin
                    x<=0;
                    if(y==H-1)sent<=1;
                    else y<=y+1'b1;
                end else x<=x+1'b1;
            end
        end else if(launch) begin
            active<=1;lref<=left_seq;rref<=right_seq;current_id<=pair_id;
            x<=0;y<=0;age<=0;drained<=0;retired<=0;sent<=0;
        end else if(pair_valid) begin
            dropped<=dropped+1'b1;
            fault<=fault|{6'b0,!core_available,!match};
        end
    end
endmodule
