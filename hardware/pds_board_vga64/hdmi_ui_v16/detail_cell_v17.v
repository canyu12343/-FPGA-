// V17 display only. Preserve each returned pixel's permission to be
// coloured. The representative disparity always came from this 2x2 block.
// No feedback to depth, candidate detection, user coordinates or Ethernet.
module detail_cell_v17(
    input wire clk,enable,
    input wire [9:0] x,input wire [8:0] y,
    input wire [7:0] luma,confidence,input wire [15:0] q,
    output wire [14:0] cell_data
);
    localparam [12:0] NA=13'h1fff;
    localparam [12:0] LIMIT=13'd32;
    wire ok=q>0 && q<16'd6144 && (confidence & 8'h52)==8'h42;
    wire [12:0] now_q=ok?q[12:0]:NA;
    reg [12:0] even_q;
    reg [7:0] even_l;
    wire [8:0] sum_l={1'b0,luma}+{1'b0,even_l};
    // Keep the original subpixel order, not sorted pairs.
    (* syn_ramstyle="block_ram" *) reg [34:0] upper[0:319];
    reg [34:0] row;
    always @(posedge clk)begin
        if(enable && !x[0])begin even_q<=now_q;even_l<=luma;end
        if(enable && x[0] && !y[0])upper[x[9:1]]<={sum_l,now_q,even_q};
        if(enable && !x[0] && y[0])row<=upper[x[9:1]];
    end
    wire [12:0] A=row[12:0],B=row[25:13],C=even_q,D=now_q;
    wire [12:0] lo0=A<B?A:B,hi0=A<B?B:A;
    wire [12:0] lo1=C<D?C:D,hi1=C<D?D:C;
    wire [12:0] small_q=lo0<lo1?lo0:lo1,big_q=hi0<hi1?hi1:hi0;
    wire [12:0] t=lo0<lo1?lo1:lo0,u=hi0<hi1?hi0:hi1;
    wire [12:0] mid=t<u?t:u,next_q=t<u?u:t;
    function within_half;
        input [12:0] val,center;
        begin
            within_half=val!=NA && center!=NA &&
                {1'b0,val}<=({1'b0,center}+14'd32) &&
                {1'b0,center}<=({1'b0,val}+14'd32);
        end
    endfunction
    wire split_pair=big_q!=NA && (mid-small_q<=LIMIT) &&
                    (next_q-mid>LIMIT) && (big_q-next_q<=LIMIT);
    wire a=within_half(A,mid),b=within_half(B,mid);
    wire c=within_half(C,mid),d=within_half(D,mid);
    // Keep adjacent pairs. An isolated or diagonal point lacks support.
    wire [3:0] sel=split_pair?4'b0:{d&(b|c),c&(a|d),b&(a|d),a&(b|c)};
    // 0 invalid, 1..64 d=[0,16), 65..96 d=[16,48), 97..120 d=[48,96).
    wire [6:0] bin_id=mid<13'd1024 ? {1'b0,mid[9:4]}:
                      mid<13'd3072 ? 7'd48+{1'b0,mid[11:6]}:7'd72+{1'b0,mid[12:7]};
    wire [9:0] lum={1'b0,row[34:26]}+{1'b0,sum_l};
    wire [13:0] lum15={lum,4'b0}-{4'b0,lum}+14'd512;
    assign cell_data={|sel ? bin_id+7'd1 : 7'd0,sel,lum15[13:10]};
endmodule
