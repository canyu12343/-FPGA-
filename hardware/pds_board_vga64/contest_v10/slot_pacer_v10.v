// OSC9 only, TX clock (125 MHz) only. The queue still owns the 12-byte
// minimum IFG and the write/read pointers. All inputs are local registers
// on this clock, including the second Gray synchronizer (never ws1).
module slot_pacer_v10 #(
    parameter integer PERIOD=2464,
    parameter integer HIGH=6
) (
    input wire clk,rst,start,
    input wire [5:0] write_gray,read_binary,
    output wire grant,
    output reg drain
);
    wire [5:0] write_binary;
    genvar b;
    generate for(b=0;b<6;b=b+1)begin: gray
        assign write_binary[b]=^write_gray[5:b];
    end endgenerate
    wire [5:0] slots=write_binary-read_binary;
    localparam [5:0] HI=HIGH, LO=HIGH-2;
    // The caller registers the issue condition. Issue at T-1 to start at T.
    localparam [11:0] WAIT_TICKS=PERIOD-2;
    reg [11:0] left;
    reg ready;
    always @(posedge clk)begin
        if(rst)begin
            drain<=0;
            left<=0;
            ready<=1;
        end else begin
            if(slots>=HI)drain<=1;
            else if(slots<=LO)drain<=0;
            if(start)begin
                left<=WAIT_TICKS;
                ready<=0;
            end else if(!ready)begin
                left<=left-1'b1;
                ready<=left==12'd1;
            end
        end
    end
    // Drain can shorten the extra wait only. Never bypass MAC busy or FIFO empty.
    assign grant=ready || drain;
endmodule
