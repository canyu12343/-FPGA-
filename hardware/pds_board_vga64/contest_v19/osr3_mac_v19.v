// Experimental E99 / OSR3 MAC, GMII byte output, TX clock only.
// PREFIX includes 8 bytes of preamble/SFD and must describe 1452-byte
// IPv4 / 1432-byte UDP lengths with the freshly computed IPv4 checksum.
// Memory latency is one clock. Do not change the slot before done.
module osr3_mac_v19 #(
    parameter integer W=640,H=480,
    parameter [31:0] CAL_ID=0,
    parameter [15:0] EPOCH=99,
    parameter CALIBRATED=1,SWAP=0,
    parameter [399:0] PREFIX=0,
    parameter [21:0] STEP=0,
    parameter [31:0] ORIGIN_X=0,ORIGIN_Y=0,F_B=0
)(
    input wire clk,rst,start,
    input wire [511:0] cert,
    input wire [95:0] meta,
    output reg busy,done,
    output wire [7:0] address,
    input wire [71:0] sample,
    output reg en,output reg [7:0] data,
    output reg fault
);
    localparam [10:0] ETH=88, UDP=138, FCS=1562, END_FCS=1566, RELEASE=1578;
    localparam CONFIG_OK=(W==640 && H==480 && EPOCH==99 && CALIBRATED!=0 &&
                          CAL_ID!=0 && STEP!=0 && F_B!=0 &&
                          PREFIX[399:336]==64'h55555555555555d5 &&
                          PREFIX[239:208]==32'h08004500 &&
                          PREFIX[207:192]==16'd1452 && PREFIX[151:144]==8'd17 &&
                          PREFIX[31:16]==16'd1432 && PREFIX[15:0]==0);
    reg [10:0] pos;
    reg [95:0] descriptor;
    reg [511:0] certificate_q;
    reg halted;
    wire grant=start && !busy;
    wire [15:0] ordinal=descriptor[63:48];
    wire signed [15:0] skew=descriptor[47:32];
    wire last_packet=ordinal==16'd1066;
    wire xyz_rd,xyz_fault;
    wire [7:0] xyz_address,body_rd;
    wire [767:0] xyz12;
    wire [3:0] xyz_count;
    wire [39:0] even_compact,odd_compact;
    wire even_bad,odd_bad;
    osr3_decode_v19 even_decoder(sample[35:0],even_compact,even_bad);
    osr3_decode_v19 odd_decoder(sample[71:36],odd_compact,odd_bad);
    osr3_xyz12_v19 #(.STEP(STEP),.ORIGIN_X(ORIGIN_X),.ORIGIN_Y(ORIGIN_Y),.F_B(F_B)) cloud(
        clk,rst,grant,meta[63:48],busy,pos,odd_compact,odd_bad,
        xyz_rd,xyz_address,xyz12,xyz_count,xyz_fault);

    // Launch two clocks before the first payload byte is consumed.
    wire launch=busy && !halted && pos==UDP-2;
    wire app_busy,app_valid,app_done,app_fault;
    // Zero the idle address across descriptor changes. A terminal slot
    // contains only 96 pairs, even if the preceding slot had 144.
    assign address=xyz_rd ? xyz_address : (app_busy ? body_rd : 8'd0);
    wire [7:0] app_byte;
    osr3_payload_v19 payload(
        .clk(clk),.rst(rst),.start(launch),.cancel(halted || (busy && start)),
        .frame_id(descriptor[95:64]),.calibration(CAL_ID),.frame_crc(descriptor[31:0]),
        .ordinal(ordinal),.skew(skew),.swap(SWAP!=0),.committed(last_packet),
        .certificate(certificate_q),.xyz12(xyz12),.xyz_count(xyz_count),
        .pair_address(body_rd),.pair_bytes(sample),.pair_bad(even_bad || odd_bad),
        .busy(app_busy),.valid(app_valid),.done(app_done),.fault(app_fault),.octet(app_byte));
    wire malformed=!CONFIG_OK || ordinal>1066 || skew < -16'sd1 || skew > 16'sd1 ||
                   (last_packet ? xyz_count!=0 : (xyz_count!=12 || descriptor[31:0]!=0));
    wire in_app=pos>=UDP && pos<FCS;
    wire stop=busy && (start || xyz_fault || app_fault ||
                      (pos==ETH && malformed) ||
                      (in_app && (!app_valid || app_done!=(pos==FCS-1'b1))));

    // Reflected Ethernet CRC from the destination address to the last
    // application byte, excluding preamble and SFD, low FCS octet first.
    function [31:0] step;
        input [31:0] c;
        input [7:0] b;
        integer i;
        reg [31:0] a;
        begin
            a=c;
            for(i=0;i<8;i=i+1)
                a=(a>>1)^((a[0]^b[i]) ? 32'hedb88320 : 32'd0);
            step=a;
        end
    endfunction
    reg [399:0] ethernet;
    reg [7:0] oct;
    reg [31:0] crc;
    reg head,body,tail;
    always @(posedge clk)begin
        if(rst)begin
            busy<=0;done<=0;pos<=0;en<=0;data<=0;crc<=32'hffffffff;
            oct<=0;head<=0;body<=0;tail<=0;fault<=0;halted<=0;
        end else begin
            done<=0;fault<=0;
            head<=busy && pos>=ETH && pos<ETH+8;
            body<=busy && pos>=ETH+8 && pos<FCS;
            tail<=busy && pos>=FCS && pos<END_FCS;
            en<=(head || body || tail) && !halted && !stop;
            data<=tail ? ~crc[7:0] : oct;
            if(body)crc<=step(crc,oct);
            else if(tail)crc<=crc>>8;
            else crc<=32'hffffffff;
            if(grant)begin
                busy<=1;pos<=0;halted<=0;
                descriptor<=meta;certificate_q<=cert;ethernet<=PREFIX;
            end else if(busy)begin
                if(stop && !halted)begin fault<=1;halted<=1;end
                if(pos>=ETH && pos<UDP)begin
                    oct<=ethernet[399:392];ethernet<={ethernet[391:0],8'd0};
                end else if(in_app)oct<=app_byte;
                if(pos==RELEASE)begin busy<=0;done<=1;end
                else pos<=pos+1'b1;
            end
        end
    end
endmodule
