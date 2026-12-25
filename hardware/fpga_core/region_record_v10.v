// Passive, nonmetric statistics for one committed frame. This companion to
// A5 4D C1 never drives admission, the certificate, or any output pixel.
// Little-endian A5 4E D1. A rejected/missing/double event cannot look clean.
module region_record_v10 #(
    parameter [15:0] EPOCH=0
)(
    input wire clk,rst,launch,cancel,commit,
    input wire [31:0] id,
    input wire valid,good,bad,
    input wire [23:0] detail,
    input wire [19:0] count,largest,
    input wire [31:0] checksum,
    input wire [3:0] hits,
    output wire [175:0] packet
);
    reg active,seen,duplicate;
    reg [5:0] state;
    reg [95:0] body;
    always @(posedge clk)begin
        if(rst || cancel || launch || commit)begin
            active<=launch && !rst && !cancel;
            seen<=0;duplicate<=0;state<=0;body<=0;
        end else if(active && valid)begin
            seen<=1;
            if(seen)duplicate<=1;
            else begin
                state<={good,bad,detail[23:20]};
                body<={checksum,largest,detail[19:0],count,hits};
            end
        end
    end
    // The UART inserts its sticky overwrite bit at packet[167].
    wire clean=active && seen && !duplicate && !valid;
    assign packet={8'hd1,1'b0,clean,state,EPOCH,body,id,16'h4ea5};
endmodule
