// 125 MHz transmit only. Ethernet broadcast on an isolated direct cable.
// IP 192.168.77.2 -> 255.255.255.255, UDP 52008. No IP fragmentation.
// OSV8 header (network order) then 640 interleaved L,R samples per row.
// IPv4 UDP checksum disabled. MAC FCS covers the complete packet.
module udp_cam_v8 #(parameter SLOT=6000)(
 input clk,rst,start,synthetic,input [31:0] fid,
 output reg busy,output reg done,output reg [18:0] rd,
 input [7:0] l,r,output reg [7:0] data,output reg en,
 output reg tap,output reg [15:0] pair);
 localparam [399:0] PREFIX={
    64'h55555555555555d5,48'hffffffffffff,48'h024f53560002,16'h0800,
    160'h4500052c0000400040112817c0a84d02ffffffff,
    64'hcb28cb2805180000};
 reg [12:0] pos;
 reg [8:0] row;
 reg [31:0] id;
 reg test_frame;
 reg [527:0] hdr;
 reg [31:0] crc;
 function [31:0] step;
    input [31:0] c;input [7:0] b;
    integer i; reg [31:0] a;
    begin a=c;
      for(i=0;i<8;i=i+1)
         a=(a>>1)^((a[0]^b[i]) ? 32'hedb88320 : 32'd0);
      step=a;
    end
 endfunction
 // Stage before CRC. Look ahead one cycle for the synchronous RAM.
 reg [7:0] oct;
 reg body,preamble,tail;
 reg [7:0] ramp;
 always @(posedge clk) begin
    if(rst) begin
      tap<=0;pair<=0;pos<=0; busy<=0;done<=0;rd<=0; row<=0;
      body<=0;preamble<=0;tail<=0;id<=0;test_frame<=0;
      en<=0;data<=0;crc<=32'hffffffff;oct<=0;ramp<=0;
    end else begin
      done<=0;
      tap<=busy && pos>=66 && pos<1346 && row[1:0]==0 && pos[2:0]==2 && !test_frame;
      pair<={r,l};
      body<=busy && pos>=8 && pos<1346;
      preamble<=busy && pos<8;
      tail<=busy && pos>=1346 && pos<1350;
      en<=body|preamble|tail;
      data<=tail ? ~crc[7:0] : oct;
      if(body) crc<=step(crc,oct);
      else if(tail) crc<=crc>>8;
      else crc<=32'hffffffff;
      if(!busy) begin
        if(start) begin
          busy<=1;id<=fid;row<=0;rd<=0;test_frame<=synthetic;pos<=0;
          hdr<={PREFIX,32'h4f535638,fid,16'd0,16'd480,16'd640,synthetic ? 16'd2 : 16'd1};
        end
      end else begin
        if(pos>=64 && pos<1344 && !pos[0] && rd<307199) rd<=rd+1'b1;
        if(pos<66) begin
          oct<=hdr[527:520];hdr<={hdr[519:0],8'h0};ramp<=row[7:0];
        end else if(pos<1346) begin
          oct<=test_frame ? (pos[0] ? ~ramp : ramp) : (pos[0] ? r : l);
          if(pos[0]) ramp<=ramp+1'b1;

        end
        if(pos==SLOT-1) begin
          pos<=0;
          if(row==479) begin busy<=0;done<=1;end
          else begin
            row<=row+1'b1;
            hdr<={PREFIX,32'h4f535638,id,7'd0,row+9'd1,16'd480,16'd640,test_frame ? 16'd2 : 16'd1};
          end
        end else pos<=pos+1'b1;
      end
    end
 end
endmodule
