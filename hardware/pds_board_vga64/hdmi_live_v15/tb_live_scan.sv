`timescale 1ns/1ps
module tb_live_scan;
    reg clk=0,rst=1;
    always #5 clk=~clk;
    reg [1:0] req=0;
    wire [1:0] mode;
    wire blank,toggle;
    wire [16:0] a;
    wire [26:0] bus;
    reg [7:0] q,l,r;
    live_scan d(clk,rst,req,mode,blank,toggle,a,l,r,1'b1,1'b1,bus);
    always @(posedge clk) begin q<=a[7:0];l<=q;r<=~q;end
    integer x,y,n,i,inside_count,shown,expected;
    reg [7:0] shade;
    reg [23:0] want;
    localparam N=1650*750;
    initial begin
        repeat(5) @(negedge clk);rst=0;
        inside_count=0;shown=0;
        for(n=0;n<N+2;n=n+1) begin
            if(n==23000) req=3;
            if(n>=23010 && n<740*1650 && mode!==0) $fatal(1,"nonblank switch");
            if(n==741*1650 && mode!==3) $fatal(1,"mode stuck");
            x=n%1650;y=n/1650;
            if(n<N) begin
                expected=(x<1280 && y>=120 && y<600) ?
                    320*((y-120)/2)+(x%640)/2 : 0;
                if(a!==expected[16:0]) $fatal(1,"read %d %d",x,y);
                if(blank!==(n==N-1)) $fatal(1,"bad rollover");
            end
            @(negedge clk);
            if(n>=2) begin
                i=n-2;x=i%1650;y=i/1650;
                if(bus[2:0]!=={(x<1280 && y<720),(x>=1390 && x<1430),(y>=725 && y<730)})
                    $fatal(1,"sync %d %d %b",x,y,bus[2:0]);
                if(bus[2]) inside_count=inside_count+1;
                if(x>=1280 || y>=720) want=0;
                else if(x==0 || x==1279 || y==0 || y==719) want=24'hd0d0d0;
                else if(y==118 || y==601 || (x>=638 && x<=641 && y>=120 && y<600))
                    want=x<640 ? 24'h42d7cb : 24'heca845;
                else if(y>=120 && y<600) begin
                    shade=320*((y-120)/2)+(x%640)/2;
                    if(x>=640) shade=~shade;
                    want={3{shade}};shown=shown+1;
                end else want=24'h081824;
                if(bus[26:3]!==want) $fatal(1,"image %d %d %h %h",x,y,bus[26:3],want);
            end
        end
        if(!toggle || inside_count!=921600 || shown!=611520) $fatal(1,"counts");
        $display("PASS 1237500 raster clocks 921600 active 611520 image and blank-only switching");
        $finish;
    end
endmodule
