// Horizontal D=96, C<=63, h<=107, P2 shared within each octet (0..44).
// Preserve every path cost. Compress ONLY the auxiliary quartet minimum:
// at least one lane had h=m, hence global min(next)<=63. Saturating each
// quartet at 63 before reducing it leaves the global answer unchanged.
module sgm_min_winner_v10(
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
    wire [7:0] leaf [0:95];
    wire [5:0] quartet [0:23];
    wire [5:0] region [0:5];
    wire [5:0] beat [0:5];
    wire [5:0] picked [0:5];
    genvar g,j;
    generate
        for(g=0;g<96;g=g+1) begin: terms
            assign leaf[g]={2'b0,cost[6*g+:6]}+{1'b0,h[7*g+:7]};
        end
        for(g=0;g<24;g=g+1) begin: groups
            wire [7:0] s=min4(leaf[g*4],leaf[g*4+1],leaf[g*4+2],leaf[g*4+3]);
            wire [7:0] c=min4({2'b0,cost[24*g+:6]},{2'b0,cost[24*g+6+:6]},
                              {2'b0,cost[24*g+12+:6]},{2'b0,cost[24*g+18+:6]});
            wire [7:0] limit=c+{1'b0,penalty[7*(g/2)+:7]};
            wire [7:0] delta=s-limit;  // signed in [-44,107]
            wire cap=!delta[7] && delta[6:0]>=global_min;
            wire [6:0] diff=s[6:0]-global_min;
            // Only selected when s-m < limit <=107. Low seven bits are exact.
            wire [5:0] normal=diff[6] ? 6'd63 : diff[5:0];
            wire [5:0] limited=limit[6] ? 6'd63 : limit[5:0];
            (* syn_preserve=1 *) reg [5:0] cached;
            always @(posedge clk) begin
                if (!rst_n) cached <= 6'd0;
                else if (advance) cached <= row_start ? c[5:0] : (cap ? limited : normal);
            end
            assign quartet[g]=cached;
        end
        for(g=0;g<6;g=g+1) begin: local16
            wire [7:0] r=min4({2'b0,quartet[4*g]},{2'b0,quartet[4*g+1]},
                               {2'b0,quartet[4*g+2]},{2'b0,quartet[4*g+3]});
            assign region[g]=r[5:0];
        end
        // Compare each unordered pair just once. Lowest index wins a tie.
        // A masked output bit has exactly five predicates and one data bit.
        for(g=0;g<6;g=g+1) begin: play
            for(j=0;j<6;j=j+1) begin: versus
                if (g<j) assign beat[g][j]=region[g]<=region[j];
                else if (g>j) assign beat[g][j]=!beat[j][g];
                else assign beat[g][j]=1'b1;
            end
            assign picked[g]={6{&beat[g]}} & region[g];
        end
    endgenerate
    assign global_min={1'b0, picked[0]|picked[1]|picked[2]|
                             picked[3]|picked[4]|picked[5]};
endmodule
