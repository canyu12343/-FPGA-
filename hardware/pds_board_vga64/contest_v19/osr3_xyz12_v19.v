// Experimental E99 projector for OSR3. Twelve groups of 24 contiguous
// raster samples. The original canonical 192-pixel slot number is retained.
// Uses only the odd half of each selected pair (all probe offsets are odd).
module osr3_xyz12_v19 #(
    parameter [21:0] STEP=0,
    parameter [31:0] ORIGIN_X=0,ORIGIN_Y=0,F_B=0
)(
    input wire clk,rst,start,
    input wire [15:0] block_index,
    input wire busy,
    input wire [10:0] pos,
    input wire [39:0] odd_sample,
    input wire odd_bad,
    output wire request,
    output wire [7:0] address,
    output reg [767:0] xyz12,
    output reg [3:0] xyz_count,
    output reg fault
);
    // floor(288*i/640) = floor(7373*i/16384) for i=0..1066.
    // The fractional part of 9*i/20 is <= .95 and the positive error
    // is < .014. For x only the low ten bits of each product are needed.
    reg [10:0] block_number;
    reg [23:0] row_product;
    reg [8:0] row;
    reg [9:0] x_part,first_x;
    always @(posedge clk)begin
        if(start)block_number<=block_index[10:0];
        row_product<=block_number*13'd7373;
        row<=row_product[22:14];
        x_part<={block_number[1:0],8'd0}+{block_number[4:0],5'd0};
        first_x<=x_part-{row[0],9'd0}-{row[2:0],7'd0};
    end
    // Request one pair per cycle for clocks 8..55, then give the port
    // back to the payload formatter. No point is requested for the tail.
    wire [5:0] probe=pos[5:0]-6'd8;
    wire [3:0] group=probe[5:2];
    wire [7:0] base={1'b0,group,3'd0}+{2'd0,group,2'd0};
    wire [3:0] offset=probe[0] ? (probe[1] ? 4'd10 : 4'd7)
                               : (probe[1] ? 4'd1 : 4'd4);
    assign request=busy && block_number<1066 && pos>=8 && pos<56;
    assign address=base+{4'd0,offset};
    wire [2:0] canonical=group[2:0]+{block_number[0],2'd0};
    wire [7:0] old_base={2'd0,canonical,3'd0}+{1'b0,canonical,4'd0};
    reg [8:0] slot,slot_q;
    reg [7:0] old_slot,old_q;
    reg load,decode;
    reg [1:0] phase,phase_q;
    reg [23:0] decoded;
    reg [3:0] best;
    reg [8:0] where_q;
    reg [7:0] old_index,flags;
    reg [12:0] q;
    reg picked;
    wire [15:0] code=decoded[15:0];
    wire [7:0] c=decoded[23:16];
    wire eligible=code>=128 && code<6144 && (c & 8'h12)==8'h02;
    wire [3:0] rank_q=eligible ? {1'b1,c[0],c[7],c[6]} : 4'd0;
    always @(posedge clk)begin
        load<=request;
        if(request)begin
            phase<=probe[1:0];slot<={address,1'b1};
            old_slot<=old_base+{3'b0,offset,1'b1};
        end
        decode<=load;
        if(load)begin
            decoded<=odd_sample[39:16];phase_q<=phase;
            slot_q<=slot;old_q<=old_slot;
        end
        picked<=decode && phase_q==3;
        if(decode && (phase_q==0 || rank_q>best))begin
            best<=rank_q;where_q<=slot_q;old_index<=old_q;flags<=c;
            q<=eligible ? code[12:0] : 13'd128;
        end
        if(rst || start)begin load<=0;decode<=0;picked<=0;end
    end

    // Same rounding, ties, sentinel and 16-bit divider as XYZ8/E99.
    wire [10:0] x0={1'b0,first_x}+{2'd0,where_q};
    reg [9:0] x;
    reg [8:0] y;
    reg [31:0] mx,my,ax,ay,px,py,pz,nx,ny;
    reg sx,sy,ssx,ssy;
    reg [29:0] d0,d1,d2,d3,d4;
    reg [18:0] side[0:15];
    integer k;
    always @(posedge clk)begin
        x<=x0>=640 ? x0[9:0]-10'd640 : x0[9:0];
        y<=row+{8'd0,(x0>=640)};
        d0<={picked,best[3]?old_index:8'hff,flags,q};
        mx<=x*STEP;my<=y*STEP;d1<=d0;
        ax<=mx-ORIGIN_X;ay<=my-ORIGIN_Y;d2<=d1;
        sx<=ax[31];sy<=ay[31];
        px<=ax[31] ? -ax:ax;py<=ay[31] ? -ay:ay;
        d3<=d2;
        d4<=d3;ssx<=sx;ssy<=sy;
        nx<=px+{12'd0,d3[12:0],7'd0};
        ny<=py+{12'd0,d3[12:0],7'd0};
        pz<=F_B+{12'd0,d3[12:0],7'd0};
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
    // The first 30 clocks flush any previous arithmetic pipeline state.
    // An incomplete field never leaves the MAC. A complete field has
    // overwritten all 768 bits even for empty candidates.
    always @(posedge clk)begin
        if(rst || start)begin xyz_count<=0;fault<=0;end
        else if(busy)begin
            if(load && odd_bad)fault<=1;
            if(pos>=30 && pos<84 && take)begin
                xyz12<={xyz12[703:0],point};
                xyz_count<=xyz_count+1'b1;
                if(xyz_count>=12 || block_number>=1066)fault<=1;
            end
        end
    end
endmodule
