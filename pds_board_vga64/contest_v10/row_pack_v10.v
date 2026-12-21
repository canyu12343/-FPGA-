// OSR1: 4 pixels in 21 bytes. Same committed OSC9 56-bit tuple at input.
// [raw L, raw R, Q6 lo, Q6 hi, confidence] x 4, then the fourth
// pixel's FPGA right-rectified luma. One synchronous read ahead.
// No changes to the frame CRC over ALL original 56-bit tuples.
module row_pack_v10(
    input wire tx,rst,load,advance,
    input wire [55:0] sample,
    output reg [7:0] address,
    output reg [7:0] value
);
    reg [2:0] phase;
    reg extra;
    always @* begin
        case (phase)
            0:value=sample[7:0];
            1:value=sample[15:8];
            2:value=sample[39:32];
            3:value=sample[47:40];
            4:value=sample[55:48];
            default:value=sample[31:24];
        endcase
    end
    always @(posedge tx) begin
        if (rst || load) begin
            phase<=0;address<=0;extra<=0;
        end else if (advance) begin
            if(phase==3)begin
                extra<=address[1:0]==2'b11;
                if(address[1:0]!=2'b11)address<=address+1'b1;
            end
            if(phase==4 && extra)address<=address+1'b1;
            if((phase==4 && !extra) || phase==5)phase<=0;
            else phase<=phase+1'b1;
        end
    end
endmodule
