`timescale 1ns/1ps
// Offline candidate only. Input is the delayed E98 tuple, low byte first.
// Keep the upstream CRC over the original 56 bits, including rectified Y.
module osr3_encode_v19(
    input wire [55:0] pixel,
    output wire [35:0] word,
    output wire bad
);
    wire [7:0] c=pixel[55:48];
    wire [15:0] q=pixel[47:32];
    wire [12:0] ordinary=q==16'hffff ? 13'd6144 : q[12:0];
    wire [19:0] symbol=c[0] ? {3'b111,q[12:0],c[7],c[5],c[3:2]} :
                              {ordinary,c[7:1]};
    assign bad=(q>=16'd6144 && q!=16'hffff) ||
               (c[0] && (q==0 || q>=16'd6144 || (c & 8'h52)!=8'h42));
    // Emit a reserved symbol as well as raising bad. The frame owner must
    // abort on bad. Never reinterpret illegal disparity as a missing sample.
    assign word={bad ? 20'hfffff : symbol,pixel[15:0]};
endmodule

module osr3_decode_v19(
    input wire [35:0] word,
    output wire [39:0] compact,
    output wire bad
);
    wire [19:0] sym=word[35:16];
    wire simple=sym<=20'hc007f;
    wire axis=sym>=20'he0010 && sym<=20'hf7fff;
    wire [15:0] q=axis ? {3'b000,sym[16:4]} :
                  (sym[19:7]==13'd6144 ? 16'hffff : {3'b000,sym[19:7]});
    wire [7:0] c=axis ? {sym[3],1'b1,sym[2],1'b0,sym[1:0],2'b11} :
                        {sym[6:0],1'b0};
    assign bad=!(simple || axis);
    // The poison disparity is outside the permitted Q6 and sentinel set.
    assign compact=bad ? {8'd0,16'hfffe,16'd0} : {c,q,word[15:0]};
endmodule

module osr3_pack_v19(
    input wire [55:0] even_pixel, odd_pixel,
    output wire [71:0] pair_bytes,
    output wire bad
);
    wire a,b;
    osr3_encode_v19 lo(even_pixel,pair_bytes[35:0],a);
    osr3_encode_v19 hi(odd_pixel,pair_bytes[71:36],b);
    assign bad=a || b;
endmodule

// Standalone UDP payload formatter. No Ethernet/PHY paths or board control.
// One-cycle synchronous 72-bit RAM port. start is accepted only while idle.
// xyz12[767:704] is the first of twelve existing canonical XYZ8 records.
// A terminal block must be explicitly committed by the upstream frame owner.
// Neither a partial datagram nor a cancelled frame may be published.
module osr3_payload_v19(
    input wire clk,rst,start,cancel,
    input wire [31:0] frame_id,calibration,frame_crc,
    input wire [15:0] ordinal,
    input wire signed [15:0] skew,
    input wire swap,committed,
    input wire [511:0] certificate,
    input wire [767:0] xyz12,
    input wire [3:0] xyz_count,
    output reg [7:0] pair_address,
    input wire [71:0] pair_bytes,
    input wire pair_bad,
    output reg busy,valid,done,fault,
    output reg [7:0] octet
);
    localparam [15:0] COUNT=16'd1067;
    localparam [10:0] START_BODY=11'd128, TAIL_END=11'd992, LAST=11'd1423;
    wire terminal=ordinal==COUNT-1'b1;
    wire illegal=ordinal>=COUNT || calibration==0 || skew < -16'sd1 || skew > 16'sd1 ||
                 (terminal ? (!committed || xyz_count!=0) : (committed || xyz_count!=12));
    wire [7:0] flags={3'b0,swap,3'b111,terminal};
    wire [255:0] header={32'h4f535233,frame_id,ordinal,COUNT,16'd640,16'd480,
                         calibration,16'd99,skew,terminal ? frame_crc : 32'd0,
                         flags,8'd6,8'd9,8'd5};
    reg [1023:0] prefix;
    reg [63:0] rest;
    reg [10:0] position;
    reg [3:0] phase;
    reg tail;
    wire pixels=position>=START_BODY && (!tail || position<TAIL_END);
    always @(posedge clk)begin
        valid<=0; done<=0; fault<=0;
        if(rst || cancel)begin
            busy<=0; pair_address<=0; position<=0; phase<=0; tail<=0; octet<=0;
        end else if(start)begin
            if(busy || illegal)begin
                fault<=1; busy<=0;
            end else begin
                busy<=1; position<=0; pair_address<=0; phase<=0; tail<=terminal;
                prefix<={header,terminal ? {certificate,256'd0} : xyz12};
            end
        end else if(busy)begin
            if(pixels && phase==0 && pair_bad)begin
                fault<=1; busy<=0;
            end else begin
                valid<=1;
                if(position<START_BODY)begin
                    octet<=prefix[1023:1016]; prefix<={prefix[1015:0],8'd0};
                end else if(pixels)begin
                    if(phase==0)begin
                        octet<=pair_bytes[7:0]; rest<=pair_bytes[71:8];
                        if(pair_address<(tail ? 8'd95 : 8'd143))
                            pair_address<=pair_address+1'b1;
                    end else begin
                        octet<=rest[7:0]; rest<={8'd0,rest[63:8]};
                    end
                    phase<=phase==8 ? 0 : phase+1'b1;
                end else octet<=0;
                if(position==LAST)begin busy<=0; done<=1; end
                else position<=position+1'b1;
            end
        end
    end
endmodule
