// V6 forward feedback already has two clocks (p0 -> s1 -> p0d).
// Retiming only the U/UL/UR paths uses the same two clocks. One instance
// per direction. The cost register is shared by all three instances.
// At p0: sample the minimum of the previous row's three local alternatives,
// AND the adaptive penalty in parallel. Reset/first-row/edge selects cost.
// At s1: limit the minimum by the registered penalty, add registered cost.
// A bubble holds the stage aligned with s1_cost. Output valid comes from p0d.
module sgm_vertical_v9 #(
    parameter integer DMAX=96, P1=8
)(
    input wire clk, rst_n, p0_valid, boundary,
    input wire [DMAX*6-1:0] previous,
    input wire [6:0] p2,
    input wire [DMAX*6-1:0] s1_cost,
    output wire [DMAX*7-1:0] p0d_next
);
    localparam integer GROUPS=(DMAX+7)/8;
    (* syn_preserve=1 *) reg [6:0] threshold [0:GROUPS-1];
    genvar g,d;
    generate
        for(g=0;g<GROUPS;g=g+1)begin: threshold_bank
            always @(posedge clk)begin
                if(!rst_n) threshold[g]<=0;
                else if(p0_valid) threshold[g]<=boundary ? 7'd0 : p2;
            end
        end
        for(d=0;d<DMAX;d=d+1)begin: lanes
            wire [6:0] center={1'b0,previous[6*d+:6]};
            wire [6:0] l,r;
            if(d==0)assign l=7'd127;
            else assign l={1'b0,previous[6*(d-1)+:6]}+P1[6:0];
            if(d==DMAX-1)assign r=7'd127;
            else assign r={1'b0,previous[6*(d+1)+:6]}+P1[6:0];
            wire ca=center<=l,cb=center<=r,ab=l<=r;
            // The winning minimum cannot exceed center (<=63).
            reg [5:0] near_min;
            always @(posedge clk)begin
                if(!rst_n)near_min<=0;
                else if(p0_valid)near_min<=({6{ca && cb}}&center[5:0])|
                           ({6{!ca && ab}}&l[5:0])|({6{!cb && !ab}}&r[5:0]);
            end
            wire [6:0] cap=threshold[d/8];
            wire [6:0] term=cap==0 ? 7'd0 : ({1'b0,near_min}<cap ? {1'b0,near_min} : cap);
            assign p0d_next[7*d+:7]={1'b0,s1_cost[6*d+:6]}+term;
        end
    endgenerate
endmodule

