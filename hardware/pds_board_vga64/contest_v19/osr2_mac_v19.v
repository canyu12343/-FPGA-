// OSR2. Keep the original 56-bit input memory and end-to-end CRC.
// Send raw L/R, native Q6 (little endian) and confidence. A receiver must
// recover BOTH omitted rectified luma bytes with the bound Q4 map and check
// the original seven-byte CRC before accepting the frame. No depth synthesis.
// 50 Ethernet/IP/UDP prefix bytes + 112 application + 1200 pixels + 4 FCS.
// PREFIX includes preamble. It must describe UDP length 1320 / IPv4 1340.
module osr2_mac_v19 #(
    parameter integer W=640, H=480,
    parameter [31:0] CAL_ID=0,
    parameter [15:0] EPOCH=99,
    parameter CALIBRATED=1, SWAP=0,
    parameter [399:0] PREFIX=0,
    parameter [21:0] STEP=0,
    parameter [31:0] ORIGIN_X=0, ORIGIN_Y=0, F_B=0
)(
    input wire clk,rst,start,
    input wire [511:0] cert,
    input wire [95:0] meta,
    output reg busy,done,
    output wire [7:0] address,
    input wire [55:0] sample,
    output reg en,output reg [7:0] data
);
    localparam [15:0] COUNT=W*H/240, WIDTH=W, HEIGHT=H;
    localparam [10:0] BODY=162, END_DATA=1362, END_FCS=1366, RELEASE=1377;
    wire last=meta[63:48]==COUNT-1;
    wire [7:0] flags={3'b000,SWAP!=0,1'b1,1'b1,CALIBRATED!=0,last};
    wire [255:0] app={32'h4f535232,meta[95:64],meta[63:48],COUNT,WIDTH,HEIGHT,
                      CAL_ID,EPOCH,meta[47:32],meta[31:0],flags,8'd6,8'd5,8'd4};
    reg last_packet;
    reg [10:0] pos;
    reg [2:0] phase;
    reg [7:0] body_rd;
    wire xyz_rd;
    wire [7:0] xyz_address,xyz_header,header;
    wire grant=start && !busy;
    assign address=xyz_rd ? xyz_address : body_rd;
    osc9_header_v12 #(.PREFIX(PREFIX)) bytes(
        clk,rst,grant,pos==0,app,cert,header);
    osr2_xyz10_v19 #(.STEP(STEP),.ORIGIN_X(ORIGIN_X),.ORIGIN_Y(ORIGIN_Y),.F_B(F_B)) cloud(
        clk,rst,grant,meta[63:48],last_packet,busy,pos,sample,xyz_rd,xyz_address,xyz_header);
    reg [7:0] oct;
    reg [31:0] crc;
    reg head,body,tail;
    function [31:0] step;
        input [31:0] c;
        input [7:0] b;
        integer i;
        reg [31:0] a;
        begin
            a=c;
            for(i=0;i<8;i=i+1)
                a=(a>>1)^((a[0]^b[i])?32'hedb88320:32'd0);
            step=a;
        end
    endfunction

    always @(posedge clk) begin
        if(rst) begin
            busy<=0;done<=0;body_rd<=0;pos<=0;phase<=0;
            en<=0;data<=0;crc<=32'hffffffff;
            oct<=0;head<=0;body<=0;tail<=0;last_packet<=0;
        end else begin
            done<=0;
            head<=busy && pos<8;
            body<=busy && pos>=8 && pos<END_DATA;
            tail<=busy && pos>=END_DATA && pos<END_FCS;
            en<=head || body || tail;
            data<=tail ? ~crc[7:0] : oct;
            if(body) crc<=step(crc,oct);
            else if(tail) crc<=crc>>8;
            else crc<=32'hffffffff;
            if(!busy) begin
                if(grant) begin
                    last_packet<=last;
                    busy<=1;pos<=0;body_rd<=0;phase<=0;
                end
            end else begin
                if(pos<BODY) begin
                    // 1279 full sets of 10 points. In the final block bytes
                    // 82..145 carry the certificate and 146..161 two points.
                    oct<=(pos>=82 && (!last_packet || pos>=146)) ? xyz_header : header;
                end else if(pos<END_DATA) begin
                    // Shared synchronous read port: issue next address
                    // on byte 3, while byte 4 still uses the present word.
                    case(phase)
                        0:oct<=sample[7:0];
                        1:oct<=sample[15:8];
                        2:oct<=sample[39:32];
                        3:begin oct<=sample[47:40];body_rd<=body_rd+1'b1;end
                        default:oct<=sample[55:48];
                    endcase
                    phase<=phase==4 ? 0 : phase+1'b1;
                end
                if(pos==RELEASE) begin busy<=0;done<=1;end
                else pos<=pos+1'b1;
            end
        end
    end
endmodule
