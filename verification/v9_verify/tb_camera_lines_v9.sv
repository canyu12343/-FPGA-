`timescale 1ns/1ps
module tb_camera_lines_v9;
    localparam W=64,H=16;
    reg clk=0,p=0,q=0,rst=1,allow=1;
    always #18.518 clk=~clk;
    always #21 p=~p;
    always #20.96 q=~q;
    reg va=0,vb=0,ha=0,hb=0;
    reg [7:0] a=0,b=0;
    wire tv1,tv2,ov1,ov2,lv,rv,le,re,lb,rb,lp,rp;
    wire [9:0] ly,ry,rd;
    wire [31:0] lf,rf,s1,s2,id,cur,ok,drop;
    wire [7:0] l,r,fault;
    wire signed [15:0] delta;
    wire launch,fire,sof,eol,commit,kill,active,matched;
    camera_lines_v9 #(.W(W),.H(H),.AW(3)) L(
        p,rst,va,ha,a,tv1,ov1,clk,rst,lp,rd,lv,lf,ly,le,lb,l);
    camera_lines_v9 #(.W(W),.H(H),.AW(3)) R(
        q,rst,vb,hb,b,tv2,ov2,clk,rst,rp,rd,rv,rf,ry,re,rb,r);
    pair_timestamp_v6 #(.MEASURE_HREF(0),.LINE_CYCLES(182),.MAX_SKEW_CYC(805)) stamp(
        .clk(clk),.rst_n(!rst),.cam1_vs_tog_async(tv1),.cam2_vs_tog_async(tv2),
        .href_left_async(ha),.href_right_async(hb),.stat_cam1_frames(s1),.stat_cam2_frames(s2),
        .pair_dline(delta),.pair_valid(matched),.pair_id(id));
    integer cycle=0,n=0,last=0,done=0,good=0,killed=0,stalls=0;
    reg freeze=0;
    wire ready=(cycle%11>2) && !freeze;
    line_pair_v9 #(.W(W),.H(H),.TIMEOUT(6000)) DUT(
        clk,rst,allow,matched,s1,s2,id,delta,lv,rv,lf,rf,ly,ry,le,re,lb,rb,lp,rp,rd,
        1'b1,ready,done==1,1'b0,launch,fire,sof,eol,commit,kill,cur,ok,drop,active,fault);

    function [15:0] color;
        input integer eye,seq,y,x;
        begin color=seq*2793+eye*977+y*317+x*67;end
    endfunction
    function [7:0] y8;
        input [15:0] t;
        reg [7:0] red,green,blue;
        begin
            red={t[15:11],t[15:13]};green={t[10:5],t[10:9]};blue={t[4:0],t[4:2]};
            y8=(red+2*green+blue)/4;
        end
    endfunction
    always @(posedge clk) if(!rst) begin
        cycle=cycle+1;
        if(done) done<=done-1;
        if(launch) begin
            if(n!=0)$fatal(1,"uncleared transaction");
            last=id;
            $display("descriptor %0d skew %0d",id,delta);
        end
        if(!ready && active)stalls=stalls+1;
        if(fire) begin
            if(sof!==(n==0) || eol!==(n%W==W-1) || cur!=last || n>=W*H)
                $fatal(1,"raster error %0d %0d",cur,n);
            if(l!==y8(color(0,last,n/W,n%W)) || r!==y8(color(1,last,n/W,n%W)))
                $fatal(1,"tag/pixel mismatch frame=%0d at %0d got=%h/%h",cur,n,l,r);
            n=n+1;
            if(n==W*H)done<=7;
        end
        if(commit) begin
            if(n!=W*H || !(last==1 || last==2 || last==5 || last==7 || last==9 || last==12))
                $fatal(1,"invalid commit %0d %0d",last,n);
            $display("COMMIT id=%0d",last);
            n=0;good=good+1;
        end
        if(kill)begin
            $display("ABORT id=%0d n=%0d flags=%b%b%b%b rows=%0d:%0d/%0d:%0d",
              last,n,!allow,DUT.malformed,DUT.timed_out,DUT.next_event,lf,ly,rf,ry);
            n=0;killed=killed+1;
        end
    end
    task automatic left_camera(input integer seq,lag,mode);
        integer x,y;
        reg [15:0] z;
        begin
            repeat(lag+2)@(negedge p);va=1;
            repeat(5)@(negedge p);va=0;
            repeat(28)@(negedge p);
            for(y=0;y<H+(mode==2);y=y+1)begin
                ha=1;
                for(x=0;x<W;x=x+1)begin
                    z=color(0,seq,y,x);
                    a=z[15:8];@(negedge p);
                    if(mode==1 && y==6 && x==W-1)ha=0;
                    a=z[7:0];@(negedge p);
                end
                ha=0;
                repeat(32)@(negedge p);
            end
        end
    endtask
    task automatic right_camera(input integer seq,lag,mode);
        integer x,y;
        reg [15:0] z;
        begin
            repeat(lag+2)@(negedge q);vb=1;
            repeat(5)@(negedge q);vb=0;
            repeat(28)@(negedge q);
            for(y=0;y<H-(mode==3);y=y+1)begin
                hb=1;
                for(x=0;x<W;x=x+1)begin
                    z=color(1,seq,y,x);
                    b=z[15:8];@(negedge q);
                    b=z[7:0];@(negedge q);
                end
                hb=0;
                repeat(32)@(negedge q);
            end
        end
    endtask
    task automatic pair(input integer seq,skew,mode);
        begin
            fork
                left_camera(seq,skew>0 ? skew*160:0,mode);
                right_camera(seq,skew<0 ? -skew*160:0,mode);
            join
            repeat(180)@(negedge clk);
        end
    endtask
    initial begin
        repeat(12)@(negedge clk);rst=0;
        pair(1,0,0);
        pair(2,2,0);
        pair(3,-2,1);
        pair(4,1,2);
        pair(5,-1,0);
        pair(6,0,3);
        pair(7,0,0);
        pair(8,3,0);
        pair(9,-2,0);
        fork
            pair(10,0,0);
            begin repeat(300)@(negedge clk);allow=0;repeat(410)@(negedge clk);allow=1;end
        join
        fork
            pair(11,0,0);
            begin repeat(135)@(negedge clk);freeze=1;repeat(1790)@(negedge clk);freeze=0;end
        join
        pair(12,0,0);
        @(negedge p);va=1;
        @(negedge q);vb=1;
        repeat(96)@(negedge clk);
        if(ok!=6 || good!=6 || killed<4 || drop<6 || !ov1 || !ov2 || stalls<1000)
           $fatal(1,"summary ok=%0d good=%0d killed=%0d drop=%0d overflow=%b%b",ok,good,killed,drop,ov1,ov2);
        $display("PASS 12 pairs, 6 complete, 6 refused, skew +/-2, mixed clocks, stalls=%0d, fault=%h",stalls,fault);
        $finish;
    end
    initial #4000000 $fatal(1,"timeout");
endmodule
