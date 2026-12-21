// Complete ZNCC datapaths, including all 363 products and 7 log2 pipelines.
// Compare all 16 internal R1 words (not just the 13 rotated window slots).
module tb_zncc_bank_v10 (
    input wire clk,rst_n,flush,step,sof,eol,
    input wire [7:0] pix_l,pix_r,conf,
    input wire ok_l,ok_r,
    input wire [15:0] q6,
    output wire [47:0] original,sharded,
    output wire [15:0] wrong,
    output wire rr_valid
);
    localparam W=1280,H=25;
    wire [7:0] la,ra,ca,lb,rb,cb;
    wire [15:0] qa,qb;
    wire va,sa,ea,vb,sb,eb;
    wire fa,ta,ka,ba,ia,fb,tb,kb,bb,ib;
    zncc11_reference #(.IMG_W(W),.IMG_H(H),.DMAX(96)) src (
        clk,rst_n,flush,step,sof,eol,pix_l,pix_r,ok_l,ok_r,q6,conf,
        va,sa,ea,la,ra,ca,qa,fa,ta,ka,ba,ia);
    zncc11_refine_v6 #(.IMG_W(W),.IMG_H(H),.DMAX(96)) dst (
        clk,rst_n,flush,step,sof,eol,pix_l,pix_r,ok_l,ok_r,q6,conf,
        vb,sb,eb,lb,rb,cb,qb,fb,tb,kb,bb,ib);
    assign original={va,sa,ea,la,ra,ca,qa,fa,ta,ka,ba,ia};
    assign sharded={vb,sb,eb,lb,rb,cb,qb,fb,tb,kb,bb,ib};
    assign rr_valid=src.r1_v;
    genvar b;
    generate for (b=0;b<16;b=b+1) begin: checks
        assign wrong[b]=(src.r1_v != dst.r1_v) || (src.r1_v && (src.r1_bank[b] != dst.r1_bank[b]));
    end endgenerate
endmodule
