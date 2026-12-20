// OSC9, 52010, 192 tuples of 7 octets. 96 bytes application header.
// The certificate is present only on the terminal, committed block.
// UDP payload 1440 < 1472. On-wire frame 1494 octets including FCS and preamble.
module contest_mac_v9 #(
    parameter W=640,H=480,parameter [31:0] CAL_ID=0,
    parameter [15:0] EPOCH=1,parameter CALIBRATED=0,SWAP=0
)(
    input wire clk,rst,start,
    input wire [511:0] cert,
    input wire [95:0] meta, // fid,index,signed dline,frame crc (last only)
    output reg busy,done,
    output reg [7:0] address,
    input wire [55:0] sample,
    output reg en,output reg [7:0] data
);
    localparam [15:0] COUNT=W*H/192, WIDTH=W, HEIGHT=H;
    localparam [399:0] PREFIX={
        64'h55555555555555d5,48'hffffffffffff,48'h024f53560002,16'h0800,
        160'h450005bc0000400040112787c0a84d02ffffffff,
        64'hcb2acb2a05a80000};
    wire last=meta[63:48]==COUNT-1;
    wire [7:0] flags={3'b000,SWAP!=0,1'b1,1'b1,CALIBRATED!=0,last};
    wire [255:0] app={32'h4f534339,meta[95:64],meta[63:48],COUNT,WIDTH,HEIGHT,
                     CAL_ID,EPOCH,meta[47:32],meta[31:0],flags,8'd6,8'd7,8'd2};
    reg [1167:0] hdr;
    reg last_packet;
    reg [10:0] pos;
    reg [2:0] phase;
    reg [7:0] oct;
    reg [31:0] crc;
    reg head,body,tail;
    function [31:0] step;
        input [31:0] c;input [7:0] b;
        integer i;reg [31:0] a;
        begin
            a=c;
            for(i=0;i<8;i=i+1)
                a=(a>>1)^((a[0]^b[i])?32'hedb88320:32'd0);
            step=a;
        end
    endfunction
    always @(posedge clk) begin
        if(rst) begin
            busy<=0;done<=0;address<=0;pos<=0;phase<=0;
            en<=0;data<=0;crc<=32'hffffffff;
            oct<=0;head<=0;body<=0;tail<=0;last_packet<=0;
        end else begin
            done<=0;
            head<=busy && pos<8;
            body<=busy && pos>=8 && pos<1490;
            tail<=busy && pos>=1490 && pos<1494;
            en<=head || body || tail;
            data<=tail ? ~crc[7:0] : oct;
            if(body) crc<=step(crc,oct);
            else if(tail) crc<=crc>>8;
            else crc<=32'hffffffff;
            if(!busy) begin
                if(start) begin
                    hdr<={PREFIX,app,cert};last_packet<=last;
                    busy<=1;pos<=0;address<=0;phase<=0;
                end
            end else begin
                if(pos<146) begin
                    oct<=(pos>=82 && !last_packet) ? 8'd0:hdr[1167:1160];
                    hdr<={hdr[1159:0],8'b0};
                end else if(pos<1490) begin
                    case(phase)
                        0:oct<=sample[7:0];
                        1:oct<=sample[15:8];
                        2:oct<=sample[23:16];
                        3:oct<=sample[31:24];
                        4:oct<=sample[39:32];
                        5:begin oct<=sample[47:40];address<=address+1'b1;end
                        default:oct<=sample[55:48];
                    endcase
                    phase<=phase==6 ? 0 : phase+1'b1;
                end
                if(pos==1505) begin busy<=0;done<=1;end
                else pos<=pos+1'b1;
            end
        end
    end
endmodule
