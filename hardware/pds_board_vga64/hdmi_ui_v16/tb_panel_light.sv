// Verify the dark no-disparity colour does not count as valid light
// in 888, 444 or 222. Classify after the mask, including on vblank switches.
module tb_panel_light;
    reg pix=0,reset=1;
    reg [2:0] request=0;
    reg [26:0] data=0;
    wire [26:0] result;
    wire phase,snap;
    wire [5:0] flags;
    reg prior;
    reg [23:0] rgb;
    integer f,x,y,n;
    hdmi_guard_pixels dut(pix,reset,request,data,result,phase,snap,flags);
    initial begin
        repeat(5) begin #1;pix=1;#1;pix=0;end
        reset=0;prior=0;n=0;
        for(f=0;f<6;f=f+1)begin
            request=f==1 ? 1 : f==2 ? 2 : 0;
            for(y=0;y<750;y=y+1)
                for(x=0;x<1650;x=x+1)begin
                    rgb=y<120 || y>=600 ? 24'hffffff : 24'h06101a;
                    if((f==4 || f==5) && y==240 && x==140)rgb=24'h666666;
                    if(f==5 && y==280 && x==975)rgb=24'h1f2e62;
                    if(x>=1280 || y>=720)rgb=0;
                    data={rgb,x<1280 && y<720,x>=1390 && x<1430,y>=725 && y<730};
                    #1;pix=1;#1;pix=0;
                    if(prior!=snap)begin
                        n=n+1;prior=snap;
                        case(n)
                            1:if(flags!==6'b000000)$fatal(1,"888 dark %b",flags);
                            2:if(flags!==6'b001000)$fatal(1,"444 dark %b",flags);
                            3:if(flags!==6'b010000)$fatal(1,"222 dark %b",flags);
                            4:if(flags!==6'b000100)$fatal(1,"left %b",flags);
                            5:if(flags!==6'b000110)$fatal(1,"both %b",flags);
                            default:$fatal(1,"extra scan");
                        endcase
                    end
                end
        end
        if(n!=5)$fatal(1,"lost scan");
        $display("PASS 7425000 pixel clocks, 888/444/222 dark versus left and both, header ignored");
        $finish;
    end
endmodule
