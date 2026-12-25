// E99 timing trial. Keep the MAC's byte numbering and its first address.
// The preamble MS byte is available without a lookup. Slot i captures
// dynamic inputs at T exactly as in the unmodified MAC; one local token
// loads at most 64 shifting bits at T+1. This cuts the path through the
// prefetched FIFO grant. No back-pressure, added cycle or packet store.
module osc9_header_v12 #(
    parameter [399:0] PREFIX=400'b0
)(
    input wire clk,
    input wire rst,
    input wire grant,
    input wire first,
    input wire [255:0] app,
    input wire [511:0] certificate,
    output wire [7:0] octet
);
    reg [767:0] captured;
    always @(posedge clk) captured <= {app,certificate};
    // 18*64+8=1160 bits remain following the first preamble byte.
    wire [1159:0] loading = {PREFIX[391:0],captured};
    wire [1159:0] header;
    wire [1159:0] shifted = {header[1151:0],8'b0};
    genvar b;
    generate
        for (b=0; b<19; b=b+1) begin : lane
            localparam integer N = b==18 ? 8 : 64;
            (* syn_preserve=1 *) reg prepare;
            reg [N-1:0] bits;
            always @(posedge clk) begin
                prepare <= grant && !rst;
                if (prepare) bits <= loading[b*64+:N];
                else bits <= shifted[b*64+:N];
            end
            assign header[b*64+:N] = bits;
        end
    endgenerate
    // Shifts outside pos=1..145 are unobserved. Once flushed the
    // entire header remains zero until the following grant.
    assign octet = first ? PREFIX[399:392] : header[1159:1152];
endmodule
