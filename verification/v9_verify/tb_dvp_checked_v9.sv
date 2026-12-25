// Raw 4x4 average and fail-closed capture fence with asynchronous BRAM read.
module tb_dvp_checked_v9;
    localparam W=7,H=5;
    reg pclk=0,rd_clk=0,rst=1,vs=0,href=0,req=0;
    always #5 pclk=!pclk;
    always #7 rd_clk=!rd_clk;
    reg [14:0] addr=0;
    reg [7:0] dat=0;
    wire [7:0] val;
    wire done,err,vs_tog;
    wire [15:0] fcnt;
    dvp_checked_v9 #(.OUT_W(W),.OUT_H(H)) dut(
        .pclk(pclk),.rst_async(rst),.vsync(vs),.href(href),.din(dat),
        .cap_req_tog(req),.cap_done_tog(done),.cap_err_flag(err),.vsync_tog(vs_tog),
        .frame_cnt(fcnt),.rd_clk(rd_clk),.rd_addr(addr),.rd_dout(val));
    reg old_done,old_err;
    always @(negedge pclk)begin
        if(!rst && done!=old_done && err!=old_err)$fatal(1,"unstable CDC error fence");
        old_done=done;old_err=err;
    end
    task boundary;
        begin
            @(negedge pclk);vs=1;repeat(3)@(negedge pclk);vs=0;
            repeat(8)@(negedge pclk);
        end
    endtask
    function integer rgb(input integer x,y,k);
        rgb=(13*x+877*y+19*k+307*x*y)&65535;
    endfunction
    function integer y8(input integer w);
        integer r,g,b;
        begin
            r=(w>>11)&31;g=(w>>5)&63;b=w&31;
            y8=((r*8+r/4)+2*(g*4+g/16)+(b*8+b/4))/4;
        end
    endfunction
    integer legacy_false_pass=0;
    task frame(input integer k);
        integer y,j,n,i,s,x,b,yp;
        begin
            req=!req;repeat(8)@(negedge pclk);boundary();
            for(y=0;y<4*H+(k==5)-(k==6);y=y+1)begin
                n=W*8;
                if(k==1 && y==0)n=n-2;
                if(k==2 && y==1)n=n-1;
                if(k==3 && y==2)n=n+1;
                if(k==4 && y==3)n=n+2;
                if(k==7 && y==7)n=n-2;
                if(k==8 && y==8)n=1;
                href=1;
                for(j=0;j<n;j=j+1)begin
                    b=rgb(j/2,y,k);
                    dat=(j%2) ? b&255 : (b>>8)&255;
                    @(negedge pclk);
                end
                href=0;repeat(5)@(negedge pclk);
            end
            boundary();
            if(done!==req || err!==(k>=1 && k<=8))$fatal(1,"mode %0d done=%d err=%d",k,done,err);
            if(err && !dut.store_error)legacy_false_pass=legacy_false_pass+1;
            if(!err)begin
                for(i=0;i<W*H;i=i+1)begin
                    s=0;
                    for(x=0;x<4;x=x+1)
                        for(yp=0;yp<4;yp=yp+1)
                            s=s+y8(rgb((i%W)*4+x,(i/W)*4+yp,k));
                    @(negedge rd_clk);addr=i;
                    @(negedge rd_clk);
                    if(val!==s/16)$fatal(1,"index %0d got %0d expected %0d",i,val,s/16);
                end
            end
        end
    endtask
    integer k;
    initial begin
        repeat(5)@(negedge pclk);rst=0;repeat(5)@(negedge pclk);
        for(k=0;k<=9;k=k+1)frame(k);
        if(legacy_false_pass<4)$fatal(1,"expected counterexamples");
        $display("PASS 2 complete, 8 malformed, legacy accepted %0d malformed, 70 exact pixels",legacy_false_pass);
        $finish;
    end
endmodule
