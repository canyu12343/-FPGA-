// Exact II=1 auxiliary feedback for D96; one register per eight-lane minimum.
// h_i=min(previous_i, previous_{i+-1}+P1); m=min(previous)
// For all eight lanes in one P2 cluster,
// min(L_i) = min( min(C_i+h_i)-m, min(C_i)+P2 ).
// This lets the slow 96 -> 24 layer run beside the global feedback, with
// no extra pixel delay. Valid domain C<=63, P1=8, 0<=P2<=44.
// On the previous winner h=m, so at least one L<=63, all L<=107.
module sgm_min_octet_v9(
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
    // Compare in parallel. The 12 registered terms correspond one-to-one to
    // registered P2 inputs. No P2 sharing across a gradient cluster boundary.
    wire [7:0] leaf [0:95], cost4 [0:23], sum4 [0:23];
    wire [6:0] octet [0:11];
    wire [7:0] regions [0:2];
    genvar i;
    generate
        for(i=0;i<96;i=i+1)begin: terms
            assign leaf[i]={2'b0,cost[6*i+:6]}+{1'b0,h[7*i+:7]};
        end
        for(i=0;i<24;i=i+1)begin: local4
            assign sum4[i]=min4(leaf[i*4],leaf[i*4+1],leaf[i*4+2],leaf[i*4+3]);
            assign cost4[i]=min4({2'b0,cost[24*i+:6]},{2'b0,cost[24*i+6+:6]},
                    {2'b0,cost[24*i+12+:6]},{2'b0,cost[24*i+18+:6]});
        end
        for(i=0;i<12;i=i+1)begin: clusters
            wire [7:0] u=sum4[2*i],v=sum4[2*i+1],c=cost4[2*i],d=cost4[2*i+1];
            wire [7:0] best_sum=u<v ? u:v;
            wire [7:0] best_cost=c<d ? c:d;
            wire [7:0] limit=best_cost+{1'b0,penalty[7*i+:7]};
            wire [7:0] delta=best_sum-limit;
            // delta is in [-44,107]. Using bit 7 as a sign is exact.
            wire cap=!delta[7] && delta[6:0]>=global_min;
            // Difference is selected only in [0,107]. Modulo 128 is exact
            // in that case even if best_sum (before subtraction) exceeds 127.
            wire [6:0] normal=best_sum[6:0]-global_min;
            (* syn_preserve=1 *) reg [6:0] cache;
            always @(posedge clk) begin
                if(!rst_n)cache<=0;
                else if(advance)cache<=row_start ? best_cost[6:0] : (cap ? limit[6:0] : normal);
            end
            assign octet[i]=cache;
        end
        for(i=0;i<3;i=i+1)begin: fanin
            assign regions[i]=min4({1'b0,octet[4*i]},{1'b0,octet[4*i+1]},
                                  {1'b0,octet[4*i+2]},{1'b0,octet[4*i+3]});
        end
    endgenerate
    // Min3 uses only three pairwise decisions, down from fifteen in min6.
    wire [6:0] a=regions[0][6:0],b=regions[1][6:0],c=regions[2][6:0];
    wire ab=a<=b,ac=a<=c,bc=b<=c;
    assign global_min=({7{ab && ac}}&a)|({7{!ab && bc}}&b)|({7{!ac && !bc}}&c);
endmodule
