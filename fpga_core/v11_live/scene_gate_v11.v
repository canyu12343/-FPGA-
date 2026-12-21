// Per-row foreground proposal for rectified 640x480 Q6. No image prediction.
// Two fixed, symmetric witness strips are outside the central working area.
// Only genuine, median-valid Q6 samples vote. Average strip positions are
// x=128 and x=512. One read and one write per cycle, no previous frame.
// On supported rows require residual >= max(IQR,4 Q6 codes) and a neighbour.
// An unsupported row does not define a table. Admit only confirmed ZNCC
// refinements there. These seeds are proposals only, never dimensions.
// The original safety and output disparity paths must remain unfiltered.
module scene_gate_v11(
    input wire clk,rst_n,
    input wire in_valid,in_sof,in_eol,
    input wire [15:0] in_q,input wire [7:0] in_conf,
    output reg out_valid,out_sof,out_eol,out_fg,
    output reg [15:0] out_q,
    output reg protocol_error,
    output reg [8:0] support_rows
);
    reg [9:0] wx;
    reg [8:0] wy;
    reg active;
    wire [9:0] x=in_sof ? 10'd0 : wx;
    wire [8:0] y=in_sof ? 9'd0 : wy;
    wire endrow=in_valid && x==639;
    wire legal=(in_q>=16'd64 && in_q<=16'd6080 && (in_conf&8'h12)==8'h02);
    wire blank_x=in_valid && x==0;
    wire tap=in_valid && legal && (x[1:0]==2);
    wire hit_l=tap && x>=98 && x<=158;
    wire hit_r=tap && x>=482 && x<=542;
    wire [12:0] code=in_q[12:0];
    reg [4:0] ln,rn;
    reg [12:0] left[0:15];
    reg [12:0] right[0:15];
    // Sorted register lists. Comparators are parallel, not a CAS chain.
    integer k;
    always @(posedge clk)begin
        if(!rst_n || blank_x)begin
            ln<=0;rn<=0;
            for(k=0;k<16;k=k+1)begin left[k]<=8191;right[k]<=8191;end
        end else begin
            if(hit_l)begin
                ln<=ln+1'b1;
                if(code<left[0])left[0]<=code;
                for(k=1;k<16;k=k+1)begin
                    if(code<left[k-1])left[k]<=left[k-1];
                    else if(code<left[k])left[k]<=code;
                end
            end
            if(hit_r)begin
                rn<=rn+1'b1;
                if(code<right[0])right[0]<=code;
                for(k=1;k<16;k=k+1)begin
                    if(code<right[k-1])right[k]<=right[k-1];
                    else if(code<right[k])right[k]<=code;
                end
            end
        end
    end
    wire [5:0] l3=ln*3-1,r3=rn*3-1;
    reg [12:0] lmid,rmid,lwidth,rwidth;
    reg [13:0] margin;
    reg signed [13:0] slope;
    reg signed [23:0] origin;
    reg supported;
    wire [12:0] spread=lwidth>rwidth ? lwidth:rwidth;
    wire [12:0] delta=lmid>rmid ? lmid-rmid:rmid-lmid;
    // The last sample is at x=542. Register order statistics, then
    // coefficients. At x=639 hand over all row state atomically.
    always @(posedge clk)begin
        if(!rst_n)begin
            lmid<=0;rmid<=0;lwidth<=0;rwidth<=0;origin<=0;support_rows<=0;
            margin<=0;slope<=0;supported<=0;
        end else if(in_valid)begin
            if(in_sof)support_rows<=0;
            if(x==550)begin
                lmid<=left[ln[4:1]];rmid<=right[rn[4:1]];
                lwidth<=left[l3[5:2]]-left[ln[4:2]];
                rwidth<=right[r3[5:2]]-right[rn[4:2]];
            end
            if(x==553)begin
                supported<=ln>=6 && rn>=6 && spread<=48 && delta<=384;
                margin<=spread<13'd4 ? 14'd4:{1'b0,spread};
                slope<=$signed({1'b0,rmid})-$signed({1'b0,lmid});
                origin<=($signed({11'b0,lmid})<<<9)-($signed({11'b0,rmid})<<<7);
            end
            if(x==639 && supported)support_rows<=support_rows+1'b1;
        end
    end
    // Row y is released while y+1 is being captured. Read at fixed II=1
    // even if the next sensor line is late. Reset invalidates all reads.
    (* syn_ramstyle="block_ram" *) reg [17:0] line[0:2047];
    reg [17:0] rd;
    reg reading;
    reg [9:0] rx;
    reg [8:0] ry;
    reg side_ok;
    reg signed [23:0] threshold;
    reg signed [13:0] step;
    wire signed [23:0] bias=($signed({10'b0,margin})<<<8)+($signed({10'b0,margin})<<<7);
    always @(posedge clk)begin
        if(in_valid)line[{y[0],x}]<={in_conf[7],legal,in_q};
        if(reading)rd<=line[{ry[0],rx}];
    end
    reg sv,ss,se,sg,sc;
    reg signed [23:0] gate;
    reg [9:0] sx;
    always @(posedge clk)begin
        if(!rst_n)begin
            wx<=0;wy<=0;active<=0;reading<=0;rx<=0;ry<=0;protocol_error<=0;
            sv<=0;ss<=0;se<=0;sg<=0;sc<=0;sx<=0;side_ok<=0;threshold<=0;gate<=0;step<=0;
        end else begin
            if(in_valid)begin
                if(in_sof)begin
                    protocol_error<=active || reading || in_eol;
                    active<=1;
                end else if(!active || in_eol!=(x==639))protocol_error<=1;
                if(x==639)begin
                    wx<=0;wy<=y==479 ? 0:y+1'b1;
                    if(y==479)active<=0;
                end else begin wx<=x+1'b1;wy<=y;end
            end
            sv<=reading;ss<=reading && rx==0 && ry==0;
            se<=reading && rx==639;sx<=rx;gate<=threshold;
            sc<=side_ok;
            sg<=!protocol_error && rx>=8 && rx<632 && ry>=8 && ry<472;
            if(reading)begin
                threshold<=threshold+{{10{step[13]}},step};
                if(rx==639)reading<=0;
                else rx<=rx+1'b1;
            end
            if(endrow)begin
                if(reading && rx!=639)protocol_error<=1;
                reading<=1;rx<=0;ry<=y;side_ok<=supported;
                step<=slope;threshold<=origin+bias;
            end
        end
    end
    // Compare 384*q against 384*(L+margin) + (x-128)*(R-L).
    // Both modes require a legal measured disparity and right coordinate.
    wire signed [23:0] d=($signed({11'b0,rd[12:0]})<<<8)+($signed({11'b0,rd[12:0]})<<<7);
    wire inside_pair={sx,6'b0}>=rd[15:0]+16'd512;
    wire addr_ok=sv && rd[16] && sg && inside_pair;
    wire hit=addr_ok && sc && d>=gate;
    wire direct=addr_ok && !sc && rd[17];
    reg pv,ps,pe,ph,pd,left_hit;
    reg [15:0] pq;
    always @(posedge clk)begin
        if(!rst_n)begin
            pv<=0;ps<=0;pe<=0;ph<=0;pd<=0;left_hit<=0;pq<=0;
            out_valid<=0;out_sof<=0;out_eol<=0;out_q<=0;out_fg<=0;
        end else begin
            pv<=sv;ps<=ss;pe<=se;ph<=hit;pd<=direct;pq<=rd[15:0];
            left_hit<=ph && !pe;
            out_valid<=pv;out_sof<=ps;out_eol<=pe;out_q<=pq;
            out_fg<=pv && (pd || (ph && (left_hit || (!pe && hit)))) && !protocol_error;
        end
    end
endmodule
