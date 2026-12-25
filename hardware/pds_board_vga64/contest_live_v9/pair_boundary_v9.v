// A camera terminal descriptor and the next SOF arrive on the same VSYNC.
// Keep one timestamp tuple until both the row reader and the stereo core are
// free. Pixels stay in the existing committed camera queues, never in here.
// 18500 cycles at 27 MHz = 0.685 ms, ~10.3 of the nominal 16 buffered lines.
// Beyond that bound force the existing reader's explicit rejection path.
module pair_boundary_v9 #(parameter integer LIMIT=18500)(
    input wire clk,rst,allow,request,active,available,
    input wire [31:0] left_seq,right_seq,pair_id,
    input wire [63:0] stamp,input wire signed [15:0] phase,
    input wire signed [31:0] dt,input wire [31:0] line_l,line_r,
    output wire permit,offer,output wire [31:0] a,b,f,
    output wire [63:0] ts,output wire signed [15:0] skew,
    output wire signed [31:0] delta,output wire [31:0] l,r,
    output reg held
);
    localparam AW=$clog2(LIMIT+1);
    reg [AW-1:0] age;
    reg [271:0] ticket;
    reg denied;
    wire [271:0] incoming={left_seq,right_seq,pair_id,stamp,phase,dt,line_l,line_r};
    assign {a,b,f,ts,skew,delta,l,r}=held ? ticket : incoming;
    wire blocked=active || !available;
    wire expired=held && (age>=LIMIT-1);
    wire overflow=held && request && blocked;
    // The reader accounts for a rejected descriptor (and cancels an
    // outstanding frame if the link went away). A bad request cannot become
    // eligible simply because the link returns while it is waiting.
    assign permit=allow && !(held && denied) && !expired && !overflow;
    assign offer=!rst && (held || request) && (!blocked || !permit);
    wire save=request && (held || !offer);
    always @(posedge clk) begin
        if(rst) begin
            held<=0;age<=0;denied<=0;
        end else if(save) begin
            held<=1;age<=0;ticket<=incoming;
            denied<=!allow || phase < -16'sd1 || phase > 16'sd1;
        end else if(offer) begin
            held<=0;age<=0;denied<=0;
        end else if(held)age<=age+1'b1;
    end
endmodule
