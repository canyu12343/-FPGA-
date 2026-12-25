// Exact II=1 auxiliary feedback for D96; one register per four-lane minimum.
// h_i=min(previous_i, previous_{i+-1}+P1); m=min(previous)
// For four consecutive lanes in one P2 cluster,
// min(L_i) = min( min(C_i+h_i)-m, min(C_i)+P2 ).
// This lets the slow 96 -> 24 layer run beside the global feedback, with
// no extra pixel delay. Valid domain C<=63, P1=8, 0<=P2<=44.
// On the previous winner h=m, so at least one L<=63, all L<=107.
module sgm_min_cache_v9(
    input wire clk, rst_n, advance, row_start,
    input wire [575:0] cost,
    input wire [671:0] h,
    input wire [83:0] penalty,
    output wire [6:0] global_min
);
    function [7:0] min4;
        input [7:0] a,b,c,d;
        reg ab,ac,ad,bc,bd,cd;
        begin
            ab=(a<=b); ac=(a<=c); ad=(a<=d);
            bc=(b<=c); bd=(b<=d); cd=(c<=d);
            min4=({8{ab && ac && ad}} & a) |
                 ({8{!ab && bc && bd}} & b) |
                 ({8{!ac && !bc && cd}} & c) |
                 ({8{!ad && !bd && !cd}} & d);
        end
    endfunction
    // All six final comparisons have equal priority. In a tie the masked
    // terms are identical, so a bitwise OR returns the same minimum.
    function [6:0] min6;
        input [41:0] terms;
        integer i,j;
        reg win;
        begin
            min6=0;
            for(i=0;i<6;i=i+1) begin
                win=1;
                for(j=0;j<6;j=j+1)
                    if(i!=j) win=win && (terms[7*i+:7]<=terms[7*j+:7]);
                min6=min6 | ({7{win}} & terms[7*i+:7]);
            end
        end
    endfunction
    wire [7:0] leaf [0:95];
    wire [7:0] quartet [0:23];
    wire [41:0] regions;
    genvar i;
    generate
        for(i=0;i<96;i=i+1) begin: terms
            assign leaf[i]={2'b0,cost[6*i+:6]}+{1'b0,h[7*i+:7]};
        end
        for(i=0;i<24;i=i+1) begin: groups
            wire [7:0] best_sum=min4(leaf[i*4],leaf[i*4+1],leaf[i*4+2],leaf[i*4+3]);
            wire [7:0] best_cost=min4({2'b0,cost[24*i+:6]},{2'b0,cost[24*i+6+:6]},
                                      {2'b0,cost[24*i+12+:6]},{2'b0,cost[24*i+18+:6]});
            wire [7:0] limit=best_cost+{1'b0,penalty[7*(i/2)+:7]};
            wire [7:0] norm=best_sum-{1'b0,global_min};
            wire [7:0] delta=best_sum-limit;
            wire capped=!delta[7] && delta[6:0]>=global_min;
            // Only the uncapped difference is narrowed; limit <= 107.
            // best_cost <= best_sum <= best_cost+107 (take the lane with
            // best_cost), so -44 <= delta <= 107; bit 7 is a valid sign.
            reg [6:0] cached;
            always @(posedge clk) begin
                if(!rst_n) cached<=0;
                else if(advance)
                    cached<=row_start ? best_cost[6:0] :
                            (capped ? limit[6:0] : norm[6:0]);
            end
            assign quartet[i]={1'b0,cached};
        end
        for(i=0;i<6;i=i+1) begin: fanin
            wire [7:0] v=min4(quartet[4*i],quartet[4*i+1],quartet[4*i+2],quartet[4*i+3]);
            assign regions[i*7+:7]=v[6:0];
        end
    endgenerate
    assign global_min=min6(regions);
endmodule
