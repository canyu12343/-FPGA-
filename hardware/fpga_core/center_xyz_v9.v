// PG200 CCL centroid projection, full first moments, one final rounding.
// Prototype. Gains include the disparity scale S (64 for Q6). Requires
// rectified P1.cx == P2.cx. Do not mix Q4 and Q6 gains.
// X = (sum_x - area*cx) * (B*S) / sum_d
// Y = (sum_y - area*cy) * (B*S*fx/fy) / sum_d
// Z = area * (fx*B*S) / sum_d     (range at mean disparity)
// These coordinates describe the visible pixel centroid at mean disparity,
// not the volumetric center of an unseen object. No spatial downsampling.
// Each accepted record generates exactly one out_valid pulse. Invalid or
// out-of-range records emit out_error with zero coordinates.
module center_xyz_v9 #(
    parameter [19:0] CX_256      = 20'd81920,
    parameter [19:0] CY_256      = 20'd61440,
    parameter [23:0] GAIN_X4096  = 24'd7969178,
    parameter [23:0] GAIN_Y4096  = 24'd7969178,
    parameter [31:0] GAIN_Z256   = 32'd291871130
)(
    input wire clk,input wire rst_n,
    input wire in_valid,output wire in_ready,
    input wire [19:0] area,input wire [31:0] sum_x,input wire [31:0] sum_y,
    input wire [33:0] sum_d,
    output reg out_valid,output reg out_error,
    output reg signed [31:0] x_mm,output reg signed [31:0] y_mm,output reg signed [31:0] z_mm
);
    localparam [3:0] IDLE=0, MUL=1, ADD_LO=2, ADD_HI=3, COMMIT=4,
                     ABSVAL=5, DIVIDE=6, ROUND_MAG=7, STORE=8, RESULT=9, FAIL=10;
    localparam [2:0] BASE_X=0, PROJ_X=1, BASE_Y=2, PROJ_Y=3, PROJ_Z=4;
    reg [3:0] state;
    reg [2:0] op;
    reg [19:0] count;
    reg [31:0] sx,sy;
    reg [33:0] den;
    reg neg;
    reg [40:0] delta;
    reg [39:0] ma;
    reg [23:0] mb;
    reg [1:0] part;
    wire [19:0] limb_a=part[1]?ma[39:20]:ma[19:0];
    wire [11:0] limb_b=part[0]?mb[23:12]:mb[11:0];
    reg [31:0] prod,upper;
    reg [63:0] accum;
    reg carry;
    wire [63:0] term=part==0?{32'd0,prod}:
                    part==1?{20'd0,prod,12'd0}:
                    part==2?{12'd0,prod,20'd0}:{prod,32'd0};
    reg [44:0] quo;
    reg [33:0] rem;
    reg [5:0] ticks;
    reg [31:0] rounded;
    reg signed [31:0] ox,oy,oz;
    wire [34:0] shifted={rem,quo[44]};
    wire [35:0] diff={1'b0,shifted}-{2'd0,den};
    assign in_ready=rst_n && state==IDLE;
    always @(posedge clk) begin
        if (!rst_n) begin
            state<=IDLE;
            out_valid<=1'b0;
            out_error<=1'b0;
            x_mm<=0;y_mm<=0;z_mm<=0;
        end else begin
            out_valid<=1'b0;
            out_error<=1'b0;
            case (state)
                IDLE: if (in_valid) begin
                    count<=area;
                    sx<=sum_x;sy<=sum_y;den<=sum_d;
                    ma<={20'd0,area};mb<={4'd0,CX_256};
                    op<=BASE_X;part<=0;accum<=0;
                    if (area==0 || sum_d<{14'd0,area} ||
                        GAIN_X4096==0 || GAIN_Y4096==0 || GAIN_Z256==0)
                        state<=FAIL;
                    else state<=MUL;
                end
                // A single 20 x 12 multiply is shared across all five products.
                MUL: begin
                    prod<=limb_a*limb_b;
                    state<=ADD_LO;
                end
                ADD_LO: begin
                    {carry,accum[31:0]}<={1'b0,accum[31:0]}+{1'b0,term[31:0]};
                    upper<=term[63:32];
                    state<=ADD_HI;
                end
                ADD_HI: begin
                    accum[63:32]<=accum[63:32]+upper+{31'b0,carry};
                    part<=part+2'd1;
                    state<=(part==3)?COMMIT:MUL;
                end
                COMMIT: begin
                    if (op==BASE_X || op==BASE_Y) begin
                        delta<={1'b0,(op==BASE_X?sx:sy),8'd0}-{1'b0,accum[39:0]};
                        state<=ABSVAL;
                    end else begin
                        // floor(N/(D*2^k)*2) = floor((N >> (k-1))/D).
                        // Retain the half-unit bit for ties away from zero.
                        // X,Y use k=20. Z uses k=8 and never exceeds 52 product bits.
                        quo<=(op==PROJ_Z)?accum[51:7]:accum[63:19];
                        ticks<=6'd45;rem<=0;
                        state<=DIVIDE;
                    end
                end
                ABSVAL: begin
                    neg<=delta[40];
                    ma<=delta[40]?(~delta[39:0]+40'd1):delta[39:0];
                    mb<=(op==BASE_X)?GAIN_X4096:GAIN_Y4096;
                    op<=(op==BASE_X)?PROJ_X:PROJ_Y;
                    part<=0;accum<=0;
                    state<=MUL;
                end
                DIVIDE: begin
                    rem<=diff[35]?shifted[33:0]:diff[33:0];
                    quo<={quo[43:0],~diff[35]};
                    ticks<=ticks-1'b1;
                    if (ticks==1) state<=ROUND_MAG;
                end
                ROUND_MAG: begin
                    rounded<={1'b0,quo[31:1]}+{31'd0,quo[0]};
                    if (|quo[44:32] || (&quo[31:0])) state<=FAIL;
                    else state<=STORE;
                end
                STORE: begin
                    part<=0;accum<=0;
                    if (op==PROJ_X) begin
                        ox<=neg?-$signed(rounded):$signed(rounded);
                        op<=BASE_Y;ma<={20'd0,count};mb<={4'd0,CY_256};
                        state<=MUL;
                    end else if (op==PROJ_Y) begin
                        oy<=neg?-$signed(rounded):$signed(rounded);
                        op<=PROJ_Z;ma<={8'd0,GAIN_Z256};mb<={4'd0,count};
                        state<=MUL;
                    end else begin
                        oz<=$signed(rounded);
                        state<=(rounded==0)?FAIL:RESULT;
                    end
                end
                RESULT: begin
                    out_valid<=1'b1;
                    x_mm<=ox;y_mm<=oy;z_mm<=oz;
                    state<=IDLE;
                end
                default: begin
                    out_valid<=1'b1;out_error<=1'b1;
                    x_mm<=0;y_mm<=0;z_mm<=0;
                    state<=IDLE;
                end
            endcase
        end
    end
endmodule

