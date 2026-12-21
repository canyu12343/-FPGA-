// One already masked 7x7 sample window per clock, raster order, index 24 center.
// All taps stay inside this window. Clamp only the smoothing footprint.
// Masking of positions outside the IMAGE is done by the caller before this port.
// Fixed 3-clock latency. Payload is don't-care on bubbles. Valid and coordinates
// travel in parallel in the adapter. The right history advances on that valid.
module aperture_descriptor_v10 #(
    parameter MODE = 3        // 0 reference, 1 binomial, 2 hybrid, 3 symmetric
)(
    input  wire clk,
    input  wire [391:0] samples,
    input  wire [47:0] original,
    output reg  [47:0] descriptor
);
    reg [9:0]  h [0:48];       // 255 * 4
    reg [11:0] v [0:48];       // 255 * 16, no intermediate rounding
    reg [47:0] old0, old1;
    wire [47:0] pick;
    always @(posedge clk) begin
        old0 <= original;
        old1 <= old0;
        descriptor <= pick;
    end
    genvar i;
    generate
        for (i=0;i<49;i=i+1) begin: pixel
            localparam A = (i%7==0) ? i : i-1;
            localparam B = (i%7==6) ? i : i+1;
            localparam C = (i<7)    ? i : i-7;
            localparam D = (i>=42)  ? i : i+7;
            always @(posedge clk) begin
                h[i] <= {2'b0,samples[8*A +: 8]} + {1'b0,samples[8*i +: 8],1'b0}
                      + {2'b0,samples[8*B +: 8]};
                v[i] <= {2'b0,h[C]} + {1'b0,h[i],1'b0} + {2'b0,h[D]};
            end
        end
        if (MODE==3) begin: ternary_pairs
            for (i=0;i<24;i=i+1) begin: pair
                // -4080..4080. +/-32 equals a two-level deadband on 8b input.
                wire signed [12:0] diff = $signed({1'b0,v[i]}) - $signed({1'b0,v[48-i]});
                assign pick[i]    = diff < -13'sd32;
                assign pick[47-i] = diff >  13'sd32;
            end
        end else begin: center
            for (i=0;i<48;i=i+1) begin: test
                localparam K = i<24 ? i : i+1;
                localparam INNER = (K%7!=0 && K%7!=6 && K>=7 && K<42);
                if (MODE==0 || (MODE==2 && INNER))
                    assign pick[i] = old1[i];
                else
                    assign pick[i] = v[K]<v[24];
            end
        end
    endgenerate
endmodule

