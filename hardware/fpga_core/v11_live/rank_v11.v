// 640x480 measuring cell. Filter CLOSED components before the four-way
// ranking. Do not crop a connected object at the boundary or lose the
// retirement of pixels, full component counts, raw disparity or alarms.
// The two desk witness strips end at x=158 and begin at x=482.
// Require an uncropped blob, a 7x7 Census span, and at least four 11x11
// support windows' worth of measured pixels (not necessarily contiguous).
module rank_v11(
    input wire clk,rst_n,start,closing,
    input wire [179:0] blob,
    input wire [19:0] cutoff,
    output reg [179:0] admitted
);
    wire [11:0] x0=blob[167:156],y0=blob[155:144];
    wire [11:0] x1=blob[143:132],y1=blob[131:120];
    wire [19:0] area=blob[119:100];
    reg [179:0] saved;
    reg interior,area_ok,spans;
    // Two stages. The frontier has eight tail clocks, two are spent here,
    // four in its top-four selector. Exactly one component can enter per cycle.
    always @(posedge clk)begin
        if(!rst_n || start)begin
            interior<=0;area_ok<=0;spans<=0;saved<=0;admitted<=0;
        end else begin
            saved<=blob;
            interior<=closing && x0>158 && x1<482 && y0>8 && y1<471;
            area_ok<=area>=cutoff && area>=20'd484;
            spans<=({1'b0,x0}+13'd6<={1'b0,x1}) && ({1'b0,y0}+13'd6<={1'b0,y1});
            admitted<=(interior && area_ok && spans) ? saved:180'd0;
        end
    end
endmodule
