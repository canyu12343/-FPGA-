// Directed commit, hysteresis, extrema, VTS priority and malformed input tests.
`timescale 1ns/1ps
module tb_exposure_v10;
    reg clk=0,rst=1,launch=0,cancel=0,fire=0,eol=0,commit=0,permit=1;
    reg [7:0] l=0,r=0;
    reg [19:0] e=1600;
    reg [9:0] g=16;
    wire pause,apply;wire [19:0] new_e;wire [9:0] new_g;
    wire [15:0] yl,yr;
    wire [7:0] sl,sr,decision,changes;
    exposure_meter_v10 #(.X0(2),.X1(34),.Y0(2),.Y1(34)) d(
      clk,rst,launch,cancel,fire,eol,commit,l,r,e,g,permit,pause,apply,new_e,new_g,yl,yr,sl,sr,decision,changes);
    always #1 clk=~clk;
    always @(posedge clk)if(apply && (!pause || launch || cancel || fire || !permit || commit ||
         new_e<16 || new_e>15680 || new_g<16 || new_g>248))$fatal(1,"guard");
    task tick;begin @(negedge clk);end endtask
    integer seen=0;
    task frame(input integer a,b,mode,expect_e,expect_g);
        integer i,j;
        begin
            launch=1;tick();launch=0;
            for(j=0;j<(mode==2 ? 33:36);j=j+1)begin
                for(i=0;i<36;i=i+1)begin
                    l=(i<2 || i>=34 || j<2 || j>=34) ? 8'd255:a;
                    r=(i<2 || i>=34 || j<2 || j>=34) ? 8'd255:b;
                    fire=1;eol=i==35;tick();fire=0;eol=0;
                    if(i==9)tick();
                end
            end
            if(mode!=2 && (yl!==a || yr!==b || sl!==(a>=248) || sr!==(b>=248)))
                $fatal(1,"ROI accumulation %d %d %d %d",yl,yr,sl,sr);
            if(mode==1)cancel=1;else commit=1;
            tick();cancel=0;commit=0;
            if(mode==3)permit=0;
            #0.1;
            if((expect_e==0 && apply!==0) || (expect_e!=0 && (apply!==1 || new_e!==expect_e || new_g!==expect_g)))
              $fatal(1,"expected %d / %d observed %b %d %d",expect_e,expect_g,apply,new_e,new_g);
            if(expect_e!=0)seen=seen+1;
            tick();permit=1;
            if(pause || changes!==seen)$fatal(1,"apply counter");
        end
    endtask
    task black;begin frame(6,8,0,0,0);end endtask
    task clear;begin rst=1;tick();rst=0;seen=0;end endtask
    initial begin
        tick();tick();rst=0;
        repeat(5)black();frame(0,0,1,0,0);  // Cancelled observation
        repeat(5)black();frame(1,1,2,0,0);  // Incomplete support
        repeat(5)black();frame(3,3,3,0,0);  // Lost priority
        repeat(5)black();frame(8,11,0,2400,16);
        e=2400;repeat(25)black();frame(0,0,0,3600,16);
        clear();e=15600;repeat(5)black();frame(0,0,0,15680,16);
        clear();e=15680;g=16;repeat(5)black();frame(0,0,0,15680,24);
        clear();e=15680;g=240;repeat(5)black();frame(0,0,0,15680,248);
        clear();e=15680;g=248;repeat(12)black();
        repeat(5)frame(8,255,0,0,0);frame(10,255,0,15680,186);
        clear();e=1600;g=17;repeat(5)frame(255,255,0,0,0);frame(255,255,0,1600,16);
        clear();e=1600;g=16;repeat(5)frame(200,10,0,0,0);frame(200,10,0,1200,16);
        clear();e=17;g=16;repeat(5)frame(250,0,0,0,0);frame(250,0,0,16,16);
        clear();e=16;g=16;repeat(8)frame(255,255,0,0,0);
        repeat(10)begin black();frame(90,90,0,0,0);end
        $display("PASS ROI, exposure range, gain, saturation, holdoff, abort, incomplete and VTS interlock");$finish;
    end
endmodule
