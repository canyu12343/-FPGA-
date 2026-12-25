// E98 high confidence flag for the OSC9 stream. The 55 other bits, including
// original Q6, are delayed but never replaced. Clock is the processing clock.
// W and H must exceed eight. The design uses one synchronous 1R1W ring.
// A word holds the full pixel at y-4 and just the required fields at y-8.
module axial_support_v11 #(
    parameter integer W=640, H=480
)(
    input wire clk,rst,launch,accept,cancel,
    input wire valid,first,eol,input wire [55:0] pixel,
    output reg send,send_first,send_eol,output reg [55:0] payload,
    output reg fault
);
    localparam integer DEPTH=4*W;
    localparam integer AW=$clog2(DEPTH);
    localparam integer DW=$clog2(DEPTH+5);
    localparam integer XW=$clog2(W);
    localparam integer YW=$clog2(H);
    localparam [DW-1:0] DELAY=DEPTH+4;
    localparam [AW-1:0] WRAP=DEPTH-1;
    localparam [XW-1:0] LASTX=W-1;
    localparam [YW-1:0] LASTY=H-1;
    localparam [XW-1:0] MAXX=W-5;
    localparam [YW-1:0] MAXY=H-5;
    function [13:0] tap;
        input [55:0] word;
        reg [15:0] q;
        begin
            q=word[47:32];
            // Raw supported, not a filled point, eligible for ZNCC.
            tap={q!=0 && q<6144 && (word[55:48]&8'h52)==8'h42,q[12:0]};
        end
    endfunction

    function compatible;
        input [13:0] a,b,m;
        reg signed [13:0] l,r;
        reg signed [14:0] bend;
        begin
            l=$signed({1'b0,a[12:0]})-$signed({1'b0,m[12:0]});
            r=$signed({1'b0,b[12:0]})-$signed({1'b0,m[12:0]});
            bend=$signed({l[13],l})+$signed({r[13],r});
            compatible=a[13] && b[13] && l>=-14'sd128 && l<=14'sd128 &&
                       r>=-14'sd128 && r<=14'sd128 && bend>=-15'sd32 && bend<=15'sd32;
        end
    endfunction

    reg active,finished;
    reg [XW-1:0] ix,ox;
    reg [YW-1:0] iy,oy;
    reg [DW-1:0] wait_for_ring,remaining;
    reg [AW-1:0] cursor,address;
    reg [69:0] memory[0:DEPTH-1];
    reg [69:0] ring;
    reg [55:0] received;
    reg step,emit;
    wire clear=rst || launch || accept || cancel;
    wire [15:0] code=pixel[47:32];
    wire malformed=valid && (finished || first!=(ix==0 && iy==0) || eol!=(ix==LASTX)
                   || (code>=16'd6144 && code!=16'hffff) || pixel[48]!=(code!=16'hffff));
    wire take=active && !clear && !fault && !malformed && (valid || remaining!=0);
    wire [13:0] top=ring[69:56],bottom=tap(received);
    wire [55:0] middle=ring[55:0];
    // No read-during-write alias: address lags cursor by one admitted token.
    // After a cancellation the first 4W+4 tokens never emit. A vertical
    // test also needs oy>=4, so no pre-launch memory can enable a flag.
    always @(posedge clk) begin
        if(take)ring<=memory[cursor];
        if(step)memory[address]<={tap(middle),received};
    end

    reg [13:0] upper[0:7],lower[0:7];
    reg [55:0] centre[0:3];
    reg [13:0] older[0:3];
    integer i;
    always @(posedge clk) begin
        if(take)begin
            address<=cursor;
            received<=valid ? pixel : 56'd0;
        end
        if(step)begin
            upper[0]<=top;lower[0]<=bottom;
            centre[0]<=middle;older[0]<=tap(centre[3]);
            for(i=1;i<8;i=i+1)begin
                upper[i]<=upper[i-1];lower[i]<=lower[i-1];
            end
            for(i=1;i<4;i=i+1)begin
                centre[i]<=centre[i-1];older[i]<=older[i-1];
            end
        end
    end
    wire [13:0] mid=tap(centre[3]);
    reg [3:0] axis_ok;
    reg voting,eligible,beginning,ending;
    reg [55:0] saved;
    wire pair_ok=(axis_ok[0] && axis_ok[1]) || (axis_ok[2] && axis_ok[3]) ||
                 ((axis_ok[0] || axis_ok[1]) && (axis_ok[2] || axis_ok[3]));
    always @(posedge clk) begin
        if(clear)begin
            active<=launch && !rst && !cancel && !accept;
            fault<=launch && !rst && (cancel || accept || valid);
            finished<=0;ix<=0;iy<=0;ox<=0;oy<=0;
            wait_for_ring<=DELAY;remaining<=0;cursor<=0;
            step<=0;emit<=0;voting<=0;send<=0;send_first<=0;send_eol<=0;
        end else begin
            if(active && malformed)fault<=1;
            step<=take;
            emit<=take && wait_for_ring==0;
            if(take)begin
                cursor<=(cursor==WRAP) ? 0:cursor+1'b1;
                if(wait_for_ring!=0)wait_for_ring<=wait_for_ring-1'b1;
                if(finished)remaining<=remaining-1'b1;
                else if(ix==LASTX)begin
                    ix<=0;
                    if(iy==LASTY)begin finished<=1;remaining<=DELAY;end
                    else iy<=iy+1'b1;
                end else ix<=ix+1'b1;
            end
            voting<=emit;
            if(emit)begin
                saved<=centre[3];
                beginning<=ox==0 && oy==0;
                ending<=ox==LASTX;
                // At any border only one complete axis is possible.
                eligible<=mid[13] && ox>=4 && ox<=MAXX && oy>=4 && oy<=MAXY;
                axis_ok[0]<=compatible(older[3],tap(middle),mid);
                axis_ok[1]<=compatible(upper[3],lower[3],mid);
                axis_ok[2]<=compatible(upper[7],bottom,mid);
                axis_ok[3]<=compatible(top,lower[7],mid);
                if(ox==LASTX)begin ox<=0;oy<=oy+1'b1;end
                else ox<=ox+1'b1;
            end
            send<=voting && !fault && !malformed;
            send_first<=voting && beginning && !fault && !malformed;
            send_eol<=voting && ending && !fault && !malformed;
            payload<={saved[55:49],eligible && pair_ok,saved[47:0]};
        end
    end
endmodule
