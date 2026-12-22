// E99. Re-use the packet header interval of the synchronous TX read port.
// This block is entirely in the MAC domain. No other writer or clock is
// added to the packet memory. One point from each 24 consecutive samples.
// Addresses refer to the *current* 192-pixel slot, including row crossings.
//
// Exactly 16 quotient bits. Input q in [128,6143] and the numerator bound
// checked by the generator guarantee that the high 8 bits are below q.
module xyz8_div_v12(
    input wire clk,
    input wire [23:0] numerator,
    input wire [12:0] denominator,
    output wire [15:0] quotient
);
    wire [12:0] rem [0:16];
    wire [12:0] den [0:16];
    wire [15:0] low [0:16];
    assign rem[0]={5'b0,numerator[23:16]};
    assign den[0]=denominator;
    assign low[0]=numerator[15:0];
    genvar j;
    generate for(j=0;j<16;j=j+1)begin: digit
        wire [13:0] trial={rem[j],low[j][15]};
        wire [13:0] reduced=trial-{1'b0,den[j]};
        reg [12:0] r,d;
        reg [15:0] tail;
        // trial < twice the divisor. With a 13-bit divisor the sign
        // of this 14-bit difference is sufficient for the comparison.
        always @(posedge clk)begin
            r<=reduced[13] ? trial[12:0] : reduced[12:0];
            d<=den[j];
            tail<={low[j][14:0],~reduced[13]};
        end
        assign rem[j+1]=r;
        assign den[j+1]=d;
        assign low[j+1]=tail;
    end endgenerate
    assign quotient=low[16];
endmodule

module xyz8_v12 #(
    // round(65536 * [B, B*cx, B*cy, B*fx]), B in mm, fx=fy, dc=0.
    // Supplied only by the bound build. No fallback camera.
    parameter [21:0] STEP=0,
    parameter [31:0] ORIGIN_X=0,ORIGIN_Y=0,F_B=0
)(
    input wire clk,rst,start,
    input wire [15:0] block_index,
    input wire busy,
    input wire [10:0] pos,
    input wire [55:0] sample,
    output wire request,
    output wire [7:0] address,
    output wire [7:0] octet
);
    // floor(192*i/640)=floor(1229*i/4096) for all i<1600.
    // Between two multiples of ten the fractional part is at most 0.9
    // and the accumulated approximation error is strictly below 0.079.
    reg [10:0] block_number;
    reg [21:0] times_row;
    reg [8:0] row;
    reg [9:0] x_part,first_x;
    always @(posedge clk)begin
        if(start)block_number<=block_index[10:0];
        times_row<=block_number*11'd1229;
        row<=times_row[20:12];
        x_part<={block_number[2:0],7'b0}+{block_number[3:0],6'b0};
        // Only low bits are needed since the exact remainder is 0..639.
        first_x<=x_part-{row[0],9'b0}-{row[2:0],7'b0};
    end

    // Prefetch four actual pixels per cell on clocks 8..39. Prefer
    // supported/refined/curved points, ties favour centre samples.
    wire [4:0] probe=pos[4:0]-5'd8;
    wire [7:0] base={2'd0,probe[4:2],3'd0}+{1'd0,probe[4:2],4'd0};
    wire [7:0] offset=probe[0] ? (probe[1] ? 8'd21 : 8'd15)
                               : (probe[1] ? 8'd3  : 8'd9);
    assign request=busy && pos>=8 && pos<40;
    assign address=base+offset;
    reg load;
    reg [1:0] phase;
    reg [7:0] slot;
    reg [3:0] best;
    reg [7:0] where_q,flags;
    reg [12:0] q;
    reg picked;
    wire [15:0] code=sample[47:32];
    wire [7:0] c=sample[55:48];
    wire eligible=code>=128 && code<6144 && (c & 8'h12)==8'h02;
    wire [3:0] rank_q=eligible ? {1'b1,c[0],c[7],c[6]} : 4'd0;
    always @(posedge clk)begin
        load<=request;phase<=probe[1:0];slot<=address;
        picked<=load && phase==3;
        if(load && (phase==0 || rank_q>best))begin
            best<=rank_q;where_q<=slot;flags<=c;
            q<=eligible ? code[12:0] : 13'd128;
        end
        if(rst || start)begin load<=0;picked<=0;end
    end
    // One winning valid pixel, or the explicit no-point marker. Do not
    // interpolate invalid Q6 codes. Coordinates start at integer pixels.
    wire [10:0] x0={1'b0,first_x}+{3'd0,where_q};
    reg [9:0] x;
    reg [8:0] y;
    reg [31:0] mx,my,ax,ay,px,py,pz,nx,ny;
    reg sx,sy,ssx,ssy;
    reg [29:0] d0,d1,d2,d3,d4;
    reg [18:0] side [0:15];
    integer k;
    always @(posedge clk)begin
        x<=x0>=640 ? x0[9:0]-10'd640 : x0[9:0];
        y<=row+{8'd0,(x0>=640)};
        d0<={picked,best[3]?where_q:8'hff,flags,q};
        mx<=x*STEP;my<=y*STEP;d1<=d0;
        ax<=mx-ORIGIN_X;ay<=my-ORIGIN_Y;d2<=d1;
        sx<=ax[31];sy<=ay[31];
        px<=ax[31] ? -ax:ax;
        py<=ay[31] ? -ay:ay;
        d3<=d2;
        d4<=d3;ssx<=sx;ssy<=sy;
        // Round magnitudes to 1/4 mm, ties away from zero.
        nx<=px+{12'b0,d3[12:0],7'b0};
        ny<=py+{12'b0,d3[12:0],7'b0};
        pz<=F_B+{12'b0,d3[12:0],7'b0};
        side[0]<={d4[29:13],ssx,ssy};
        for(k=1;k<16;k=k+1)side[k]<=side[k-1];
    end
    wire [15:0] ux,uy,uz;
    xyz8_div_v12 dx(clk,nx[31:8],d4[12:0],ux);
    xyz8_div_v12 dy(clk,ny[31:8],d4[12:0],uy);
    xyz8_div_v12 dz(clk,pz[31:8],d4[12:0],uz);
    wire [18:0] aligned=side[15];
    wire [15:0] vx=aligned[1] ? -ux:ux;
    wire [15:0] vy=aligned[0] ? -uy:uy;
    reg [63:0] point;
    reg take;
    always @(posedge clk)begin
        take<=aligned[18];
        point<=aligned[17:10]==8'hff ? 64'hff00000000000000 :
               {aligned[17:2],vx,vy,uz};
    end

    // Ignore uninitialized arithmetic registers and the previous packet
    // outside the deterministic output window. All eight words must
    // arrive before byte 82. A failure sends an illegal all-zero field.
    reg [511:0] words;
    reg [3:0] count;
    always @(posedge clk)begin
        if(rst || start)count<=0;
        else if(busy && pos>=24 && pos<80 && take)begin
            words<={words[447:0],point};
            count<=count+1'b1;
        end else if(busy && pos>=82 && pos<146)words<={words[503:0],8'd0};
    end
    assign octet=count==8 ? words[511:504] : 8'd0;
endmodule
