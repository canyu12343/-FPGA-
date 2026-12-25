// B2m and B3 keep the original global winner and mask semantics. Each
// octet resolves its TWO neighbours in parallel with global reduction.
// Boundary wires point to the real neighbouring octet, never a local wrap.
// B3 then selects {interior, sign, abs(C- - C+), g} and only rounds.
// The valid token and the selected group travel in the existing B3 FFs.
module sgm_local_curve_v9 #(
    parameter DMAX=96, FRAC=6, STRICT_C63=1
)(
    input clk,rst_n,in_valid,
    input [DMAX*10-1:0] costs,input [DMAX-1:0] mask,
    input [((DMAX+7)/8)*18-1:0] winners,
    input [7:0] b3_best,
    output [9:0] gain, output [16:0] remainder,
    output negative,interior
);
    localparam NG=(DMAX+7)/8;
    wire [21:0] terms [0:NG-1];
    genvar g,j;
    generate for(g=0;g<NG;g=g+1) begin: grp
        wire [9:0] lower [0:7];
        wire [9:0] upper [0:7];
        wire [7:0] admissible;
        for(j=0;j<8;j=j+1) begin: lane
            localparam D=8*g+j;
            if(D>0 && D<DMAX) begin: prev_d
                assign lower[j]=costs[(D-1)*10+:10];
            end else begin: no_prev
                assign lower[j]=0;
            end
            if(D+1<DMAX) begin: next_d
                assign upper[j]=costs[(D+1)*10+:10];
            end else begin: no_next
                assign upper[j]=0;
            end
            if(D>0 && D+1<DMAX) begin: both
                assign admissible[j]=(STRICT_C63==0) || (mask[D-1] && mask[D+1]);
            end else begin: edge_d
                assign admissible[j]=1'b0;
            end
        end
        wire [2:0] ix=winners[g*18+:3];
        wire [9:0] mid=winners[g*18+8+:10];
        wire [9:0] cm=lower[ix], cp=upper[ix];
        wire [10:0] forward={1'b0,cm}-{1'b0,cp};
        wire [9:0] backward=cp-cm;
        wire neg=forward[10];
        wire [9:0] mag=neg ? backward:forward[9:0];
        wire [10:0] dm={1'b0,cm}-{1'b0,mid};
        wire [10:0] dp={1'b0,cp}-{1'b0,mid};
        // Saturation is needed for an invalid neighbour at a strict edge.
        wire [10:0] top=neg ? dp:dm;
        reg [21:0] q;
        always @(posedge clk) begin
            if(!rst_n) q<=0;
            else if(in_valid)
                q<={admissible[ix],neg,mag,(top[10] ? 10'd0:top[9:0])};
        end
        assign terms[g]=q;
    end endgenerate
    wire valid=(b3_best!=8'hff) && ({1'b0,b3_best}<DMAX);
    wire [4:0] choice=valid ? b3_best[7:3] : 5'd0;
    wire [9:0] magnitude;
    assign {interior,negative,magnitude,gain}=valid ? terms[choice]:22'd0;
    assign remainder=({7'd0,magnitude}<<(FRAC-1))+{8'd0,gain[9:1]};
endmodule
