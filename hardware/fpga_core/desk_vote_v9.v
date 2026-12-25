// One-bit square support, K=3 or 5. The sample stream may contain bubbles.
// At position i + R*(W+1), all contributors to pixel i are in the shift
// register. Mask BOTH axes so the right margin cannot wrap to the next row.
// The final D virtual inputs are zeros. All padding is internal.
module desk_vote_v9 #(parameter integer W=320,H=240,K=5,T=13)(
    input wire clk,input wire rst_n,
    input wire in_valid,in_first,in_last,in_value,
    output reg out_valid,out_first,out_last,out_value
);
    localparam integer R=K/2;
    localparam integer D=R*(W+1);
    (* syn_srlstyle="registers" *) reg [2*D-1:0] delay_bits;
    reg [11:0] warm,drain;
    reg [9:0] x;
    reg [8:0] y;
    wire zero=drain!=0;
    wire fire=in_valid || zero;
    wire issue=fire && !(in_valid && in_first) && warm==0;
    wire [2*D:0] taps={delay_bits,zero?1'b0:in_value};
    wire [K-1:0] along,down;
    wire [K*K-1:0] votes;
    genvar c,r;
    generate
        for(c=0;c<K;c=c+1)begin: border
            if(c<R)begin
                assign along[c]=x>=R-c;
                assign down[c]=y>=R-c;
            end else begin
                assign along[c]=x<W+R-c;
                assign down[c]=y<H+R-c;
            end
        end
        for(r=0;r<K;r=r+1)begin: row
            for(c=0;c<K;c=c+1)begin: bit_at
                assign votes[r*K+c]=down[r] && along[c] && taps[(K-1-r)*W+K-1-c];
            end
        end
    endgenerate
    reg [K*K-1:0] sample;
    reg issued,first,last;
    integer i;
    reg [5:0] count;
    always @(*)begin
        count=0;
        for(i=0;i<K*K;i=i+1)count=count+sample[i];
    end
    // Invalid history can remain uninitialised. The x and y guards never
    // expose a tap from a previous frame, even after an interrupted drain.
    always @(posedge clk) if(fire)delay_bits<=taps[2*D-1:0];
    always @(posedge clk)begin
        if(!rst_n)begin
            warm<=0;drain<=0;x<=0;y<=0;issued<=0;first<=0;last<=0;
            out_valid<=0;out_first<=0;out_last<=0;out_value<=0;
        end else begin
            issued<=issue;
            first<=issue && x==0 && y==0;
            last<=issue && x==W-1 && y==H-1;
            if(issue)sample<=votes;
            out_valid<=issued;
            out_first<=first;
            out_last<=last;
            out_value<=issued && count>=T;
            if(in_first && in_valid)begin
                warm<=D-1;drain<=0;x<=0;y<=0;
            end else if(fire)begin
                if(warm!=0)warm<=warm-1'b1;
                if(in_last && in_valid)drain<=D;
                else if(zero)drain<=drain-1'b1;
                if(issue)begin
                    if(x==W-1)begin x<=0;y<=(y==H-1)?0:y+1'b1;end
                    else x<=x+1'b1;
                end
            end
        end
    end
endmodule
