// Scores include exact output timing on arbitrary bubbles, reset and the
// final padded rows. Expected words come from an independent integer model.
module tb_aperture_v10;
    parameter W=34,H=13,D=12,S=1,N=1,C=1;
    reg clk=0;
    always #4 clk=~clk;
    reg [21:0] stimulus [0:C-1];
    reg [7*D+10:0] expected [0:N-1];
    reg [21:0] now;
    wire rst_n,in_valid,sof,eol,ok_l,ok_r;
    wire [7:0] left,right;
    assign {rst_n,in_valid,sof,eol,ok_l,ok_r,left,right}=now;
    wire v,s,t,o;
    wire [7:0] y;
    wire [D-1:0] mask;
    wire [6*D-1:0] cost;
    ad_census7_omni #(.IMG_W(W),.IMG_H(H),.DMAX(D),.STRICT_MASK(1),.DRAIN_STRIDE(S)) dut(
        .clk(clk),.rst_n(rst_n),.in_valid(in_valid),.in_sof(sof),.in_eol(eol),
        .in_left(left),.in_right(right),.in_left_ok(ok_l),.in_right_ok(ok_r),
        .out_valid(v),.out_sof(s),.out_eol(t),.out_luma(y),.out_left_ok(o),
        .out_cand_valid(mask),.out_cost_vec(cost));
    wire [7*D+10:0] got={s,t,o,y,mask,cost};
    reg [4:0] emit;
    integer i,j;
    initial begin
        $readmemh("in.hex",stimulus);
        $readmemh("out.hex",expected);
        j=0;
        emit=0;
        for(i=0;i<C;i=i+1) begin
            now=stimulus[i];
            #1;
            if (!rst_n) emit=0;
            else emit={emit[3:0],dut.cen_v_r};
            @(posedge clk); #1;
            if(dut.ap_fault!==1'b0) $fatal(1,"partial-frame queue failure");
            if(v!==emit[4]) $fatal(1,"misaligned valid cycle=%0d expected=%b got=%b",i,emit[4],v);
            if(v) begin
                if(j>=N || got!==expected[j])
                    $fatal(1,"cost mismatch cycle=%0d output=%0d got=%h expected=%h",i,j,got,expected[j]);
                j=j+1;
            end
            @(negedge clk);
        end
        if(j!=N) $fatal(1,"wrong pixel count %0d/%0d",j,N);
        $display("PASS pixels=%0d candidates=%0d cycles=%0d",j,j*D,C);
        $finish;
    end
endmodule
