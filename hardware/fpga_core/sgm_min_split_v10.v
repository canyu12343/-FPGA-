// II=1 horizontal path, exact minimum with uncapped and capped branches
// independently registered. No change to path vectors or output latency.
// C_i <= 63, H_i in [m,107], P2_g <= 44, g=floor(i/8).
// min_i L_i = min( min_g(min_{i in g}(H_i+C_i)-m),
//                  min_g(min_{i in g}(C_i)+P2_g) ).
// At row_start the second term becomes min(C). The first is >= min(C)
// even after a bubble. Keep full unsigned 8-bit sums. No wrap or clamp.
// A winning prior lane always has H=m so the final minimum is <= 63.
module sgm_min_split_v10(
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
    wire [7:0] leaf[0:95],sum4[0:23],cost4[0:23];
    wire [7:0] normal[0:11],bound[0:11],ceiling[0:3],region[0:3];
    genvar i;
    generate
        for(i=0;i<96;i=i+1)begin: terms
            assign leaf[i]={2'b0,cost[6*i+:6]}+{1'b0,h[7*i+:7]};
        end
        for(i=0;i<24;i=i+1)begin: local4
            assign sum4[i]=min4(leaf[4*i],leaf[4*i+1],leaf[4*i+2],leaf[4*i+3]);
            assign cost4[i]=min4({2'b0,cost[24*i+:6]},{2'b0,cost[24*i+6+:6]},
                                 {2'b0,cost[24*i+12+:6]},{2'b0,cost[24*i+18+:6]});
        end
        for(i=0;i<12;i=i+1)begin: clusters
            wire [7:0] u=sum4[2*i],v=sum4[2*i+1],a=cost4[2*i],b=cost4[2*i+1];
            wire [7:0] best_sum=u<v ? u:v;
            wire [7:0] best_cost=a<b ? a:b;
            wire [7:0] uncapped=best_sum-{1'b0,global_min};
            wire [7:0] limited=best_cost+(row_start ? 8'd0 : {1'b0,penalty[7*i+:7]});
            (* syn_preserve=1 *) reg [7:0] normal_reg;
            always @(posedge clk) begin
                if (!rst_n) normal_reg<=8'd0;
                else if (advance) normal_reg<=uncapped;
            end
            assign normal[i]=normal_reg;
            assign bound[i]=limited;
        end
        for(i=0;i<4;i=i+1)begin: regions
            // P2 may differ between octets. Collect three independent
            // upper bounds at each register, without any previous L input.
            wire [7:0] cap=min4(bound[3*i],bound[3*i+1],bound[3*i+2],8'hff);
            (* syn_preserve=1 *) reg [6:0] cap_reg;
            always @(posedge clk) begin
                if (!rst_n) cap_reg<=7'd0;
                else if (advance) cap_reg<=cap[6:0];
            end
            assign ceiling[i]={1'b0,cap_reg};
            assign region[i]=min4(normal[3*i],normal[3*i+1],normal[3*i+2],ceiling[i]);
        end
    endgenerate
    wire [7:0] result=min4(region[0],region[1],region[2],region[3]);
    assign global_min={1'b0,result[5:0]};
endmodule
