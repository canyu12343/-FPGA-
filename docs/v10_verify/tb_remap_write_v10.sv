// Boundary and arbitrary query scheduling, no synthesis assumptions.
`timescale 1ns/1ps
module tb_remap_write_v10 #(parameter W=32,H=24,R=8,COUNT=90000);
    reg clk=0, rst_n=0;
    reg valid=0,sof=0,eol=0,req=0,rs=0,re=0;
    reg [7:0] pixel=0;
    reg signed [15:0] u=0,v=0;
    wire [107:0] a,b;
    remap_ref #(W,H,R) old (clk,rst_n,valid,sof,eol,pixel,req,rs,re,u,v,
             a[107],a[106],a[105],a[104:97],a[96],a[95:64],a[63:32],a[31:0]);
    remap_bilinear #(W,H,R) dut (clk,rst_n,valid,sof,eol,pixel,req,rs,re,u,v,
             b[107],b[106],b[105],b[104:97],b[96],b[95:64],b[63:32],b[31:0]);
    always #5 clk=!clk;
    integer i,x=0,y=0,frame=0,kind,requests=0,good=0,coll=0,poison=0,fresh=0;
    integer oldcoll=0,oldpoison=0;
    reg [31:0] prng=32'h9e3779b9;
    integer target,uu,vv;
    initial begin
        for(i=0;i<COUNT;i=i+1) begin
            @(negedge clk);
            if(i>=3)begin
                if(a!==b || (^b)===1'bx)begin
                    $display("mismatch i=%0d a=%h b=%h",i,a,b);$fatal(1);
                end
                if(a[107])begin
                    requests=requests+1;
                    if(a[96])good=good+1;
                    else if(a[104:97]!==0)$fatal(1,"invalid pixel not suppressed");
                end
                if(a[31:0]>oldcoll)coll=coll+1;
                if(a[63:32]>oldpoison)poison=poison+1;
                oldcoll=a[31:0];oldpoison=a[63:32];
            end
            prng=prng^(prng<<13);prng=prng^(prng>>17);prng=prng^(prng<<5);
            rst_n=(i>3) && i!=(COUNT*3/5) && i!=COUNT-13;
            if(!rst_n)begin x=0;y=0;frame=frame+1;end
            valid=rst_n && (i<COUNT/4 || prng[2:0]!=0);
            sof=valid && ((x==0 && y==0) || (i>COUNT/2 && prng[19:9]==0));
            if(sof)begin x=0;y=0;fresh=fresh+1;end
            eol=valid && ((x==W-1 && (i<COUNT/4 || prng[6:4]!=0)) ||
                 (i>COUNT/4 && prng[15:7]==1));
            pixel=prng[31:24]^(y+frame);
            req=rst_n && (i<COUNT/4 || prng[23:21]!=1);
            rs=req&&x==1;re=req&&x==W-1;
            case(prng[5:3])
                0: target=y;
                1: target=y-1;
                2: target=y-R;
                3: target=(prng[20:9]%(H+3))-1;
                default: target=y-2;
            endcase
            uu=prng[9] ? x:prng[25:10]%(W+2)-1;
            u=uu*16+prng[19:16]; v=target*16+prng[23:20];
            if(valid)begin
                if(eol||x==W-1)begin
                    x=0;y=y+1;
                    if(y==H)begin y=0;frame=frame+1;end
                end else x=x+1;
            end
        end
        if(good<300 || coll<200 || poison<10 || fresh<2)$fatal(1,"coverage");
        $display("PASS W=%0d H=%0d R=%0d cycles=%0d requests=%0d covered=%0d collisions=%0d poison=%0d frames=%0d",
                W,H,R,COUNT,requests,good,coll,poison,fresh);
        $finish;
    end
endmodule
