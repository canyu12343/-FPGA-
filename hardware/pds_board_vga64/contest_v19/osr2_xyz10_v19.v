// OSR2. Ten 24-pixel groups per 240-pixel FIFO slot, including groups
// that straddle a line break. The group representative and the encoded
// where byte remain identical to E99's canonical eight-groups-per-block
// layout. The terminal block contributes only the first two points.
module osr2_xyz10_v19 #(
    // round(65536 * [B, B*cx, B*cy, B*fx]), B in mm, fx=fy, dc=0.
    // Supplied only by the bound build. No fallback camera.
    parameter [21:0] STEP=0,
    parameter [31:0] ORIGIN_X=0,ORIGIN_Y=0,F_B=0
)(
    input wire clk,rst,start,
    input wire [15:0] block_index,
    input wire last_packet,busy,
    input wire [10:0] pos,
    input wire [55:0] sample,
    output wire request,
    output wire [7:0] address,
    output wire [7:0] octet
);
    // Each slot starts at x=(240*i) mod 640, y=floor(3*i/8).
    // All products fit in 12 bits for i<=1279. No divider or DSP required.
    reg [10:0] block_number;
    reg [11:0] three_times;
    reg [8:0] row;
    reg [9:0] first_x;
    always @(posedge clk)begin
        if(start)block_number<=block_index[10:0];
        three_times<={block_number,1'b0}+{1'b0,block_number};
        row<=three_times[11:3];
        case(block_number[2:0])
            3'd0:first_x<=10'd0;
            3'd1:first_x<=10'd240;
            3'd2:first_x<=10'd480;
            3'd3:first_x<=10'd80;
            3'd4:first_x<=10'd320;
            3'd5:first_x<=10'd560;
            3'd6:first_x<=10'd160;
            default:first_x<=10'd400;
        endcase
    end

    // Read 4 candidates for each group in clocks 8..47. Keep E99 ranking
    // and ties, using the same single registered read port as the payload.
    wire [5:0] probe=pos[5:0]-6'd8;
    wire [7:0] base={1'b0,probe[5:2],3'd0}+{probe[5:2],4'd0};
    wire [7:0] offset=probe[0] ? (probe[1] ? 8'd21 : 8'd15)
                               : (probe[1] ? 8'd3  : 8'd9);
    assign request=busy && pos>=8 && pos<48;
    assign address=base+offset;
    reg load;
    reg [1:0] phase;
    reg [7:0] slot;
    // Canonical group = (10*block_number+group) mod 8. Computing the
    // three-bit group before adding the candidate offset avoids a second
    // eight-bit add, compare and correction in the 125 MHz request path.
    wire [2:0] canonical=probe[4:2]+{block_number[1:0],1'b0};
    wire [7:0] old_base={2'd0,canonical,3'd0}+{1'b0,canonical,4'd0};
    reg [7:0] old_slot,old_index;
    reg [3:0] best;
    reg [7:0] where_q,flags;
    reg [12:0] q;
    reg picked;
    wire [15:0] code=sample[47:32];
    wire [7:0] c=sample[55:48];
    wire eligible=code>=128 && code<6144 && (c & 8'h12)==8'h02;
    wire [3:0] rank_q=eligible ? {1'b1,c[0],c[7],c[6]} : 4'd0;
    always @(posedge clk)begin
        load<=request;phase<=probe[1:0];slot<=address;old_slot<=old_base+offset;
        picked<=load && phase==3;
        if(load && (phase==0 || rank_q>best))begin
            best<=rank_q;where_q<=slot;old_index<=old_slot;flags<=c;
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
        d0<={picked,best[3]?old_index:8'hff,flags,q};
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
    // outside the deterministic output window. All ten words must
    // arrive before byte 82. A failure sends an illegal all-zero field.
    reg [639:0] words;
    reg [3:0] count;
    always @(posedge clk)begin
        if(rst || start)count<=0;
        else if(busy && pos>=24 && pos<80 && take)begin
            words<={words[575:0],point};
            count<=count+1'b1;
        end else if(busy && pos>=82 && pos<162 && (!last_packet || pos>=146))words<={words[631:0],8'd0};
    end
    assign octet=count==10 ? words[639:632] : 8'd0;
endmodule
